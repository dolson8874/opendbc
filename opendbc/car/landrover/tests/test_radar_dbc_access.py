"""DBC migration cases prepared for the later FPGA integration verification.

These independent raw vectors intentionally do not use the production packer.
"""
from pathlib import Path
import re

import pytest

from opendbc import DBC_PATH
from opendbc.car.landrover.radar_dbc import RadarLayout
from opendbc.car.landrover.radar_interface import RadarScan, RadarScanDecoder
from opendbc.car.landrover.tests.radar_test_messages import seal_frames

DBC = 'landrover_defender_radar_can1'


def metadata_payloads(layout, slot, words):
  members = layout.slots[slot]
  return {address: word.to_bytes(layout.messages[address].size, 'little')
          for address, word in zip(members[:5], words, strict=True)}


@pytest.mark.parametrize('slot', [0, 9, 10, 39])
@pytest.mark.parametrize('classification', range(16))
@pytest.mark.parametrize('pattern', ['normal', 'm0', 'combined', 'near_miss'])
def test_slot_metadata_preserves_independent_legacy_windows(slot, classification, pattern):
  layout = RadarLayout(DBC)
  words = [0, 0, 0, 0, ((slot + 1) << 20) | (classification << 16)]
  if pattern == 'm0':
    words[0] = 0x1fdfc50 << 36
  elif pattern in ('combined', 'near_miss'):
    words[1] = (127 << 33) | (800 << 15)
    words[2] = 367 << 8
    words[3] = (1 if pattern == 'near_miss' else 0) << 15
  payloads = metadata_payloads(layout, slot, words)
  observed = layout.slot_metadata(payloads, slot)
  assert observed.index_raw == slot + 1
  assert observed.classification_raw == classification
  assert observed.reinitialized == (pattern in ('m0', 'combined'))
  decoder = RadarScanDecoder(DBC)
  assert decoder.slot_metadata(slot) is None
  decoder.latest = RadarScan(1, 0, raw=payloads)
  assert decoder.slot_metadata(slot) == observed
  assert decoder.slot_metadata(-1) is None and decoder.slot_metadata(40) is None


def test_metadata_uses_dbc_position_instead_of_ui_bit_shifts(tmp_path):
  source = (Path(DBC_PATH) / f'{DBC}.dbc').read_text()
  source = source.replace('PATTERN_I36_U28_RAW : 36|28', 'PATTERN_I36_U28_RAW : 35|28')
  path = tmp_path / 'shifted_patterns.dbc'
  path.write_text(source)
  layout = RadarLayout(str(path))
  payloads = metadata_payloads(layout, 0, [0x1fdfc50 << 35, 0, 0, 0, 1 << 20])
  assert layout.slot_metadata(payloads, 0).reinitialized


def test_integrity_addresses_come_from_dbc_message_names(tmp_path):
  source = (Path(DBC_PATH) / f'{DBC}.dbc').read_text()
  source = re.sub(r'^(BO_ )(\d+)( )', lambda match: match[1] + str(int(match[2]) + 4096) + match[3],
                  source, flags=re.MULTILINE)
  path = tmp_path / 'moved_radar.dbc'
  path.write_text(source)
  original = RadarLayout(DBC)
  packets = [(address, bytes(message.size), 1) for address, message in sorted(original.messages.items())]
  packets = seal_frames(packets, 17)
  moved = RadarLayout(str(path))
  payloads = {address + 4096: data for address, data, _ in packets}
  assert moved.scan_header == original.scan_header + 4096
  assert moved.publication_counter(payloads) == 17
  assert moved.integrity_error(payloads) is None
