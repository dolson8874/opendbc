from pathlib import Path

import pytest

from opendbc import DBC_PATH
from opendbc.can.packer import CANPacker
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.landrover.cruise_hud import CruiseHud, DisplayUnits, UNIT_TIMEOUT_NS
from opendbc.car.landrover.landrovercan import defender_crc

DBC = 'landrover_defender_2023'
START = 1_000_000_000


def report(counter=0, metadata=0x12, h=80, flags=0x30, mode=3):
  data = bytes([flags | counter, mode, h, metadata, 0, 0, 0])
  return bytes([defender_crc(data[:4])]) + data


def unit_data(imperial):
  return CANPacker(DBC).make_can_msg('DisplayUnits', 0, {'DISPLAY_UNIT_IMPERIAL_RAW': imperial})[1]


@pytest.mark.parametrize('metadata,wire', [(0,'85 37 03 50 00 00 00 00'),(0x12,'72 37 03 50 12 00 00 00'),
                                       (0x13,'6f 37 03 50 13 00 00 00'),(0x10,'48 37 03 50 10 00 00 00')])
def test_independent_vectors_match_dbc_metadata_and_crc(metadata, wire):
  state = CruiseHud(DBC)
  data = bytes.fromhex(wire)
  assert report(7, metadata) == data
  state.receive(data, START)
  assert state.transport_valid and state.active
  assert state.format_version == metadata >> 4
  assert state.unit_imperial == ({0x12:False,0x13:True}.get(metadata))


@pytest.mark.parametrize('metadata', range(256))
def test_all_metadata_values_preserve_core_and_only_known_units_are_used(metadata):
  state = CruiseHud(DBC)
  state.receive(report(metadata=metadata), START)
  assert state.transport_valid and state.active
  known_unit = bool(metadata & 1) if metadata >> 4 == 1 and metadata & 2 else None
  assert state.unit_imperial is known_unit


@pytest.mark.parametrize('metadata,expected', [(0x12,35 * CV.KPH_TO_MS),(0x13,35 * CV.MPH_TO_MS),(0x10,None),(0,None)])
def test_speed_uses_report_unit_without_guessing(metadata, expected):
  state = CruiseHud(DBC)
  state.receive(report(metadata=metadata, h=35), START)
  assert state.set_speed_mps == pytest.approx(expected) if expected is not None else state.set_speed_mps is None


def test_legacy_latest_can0_unit_is_corrected_by_later_h_without_acc_edges():
  state = CruiseHud(DBC)
  state.units.receive(unit_data(True), START)
  state.receive(report(metadata=0,h=35), START)
  assert state.set_speed_mps == pytest.approx(35 * CV.MPH_TO_MS)
  assert state.unit_source == 'can0'
  state.units.receive(unit_data(False), START + 50_000_000)
  assert state.active and state.set_speed_mps == pytest.approx(35 * CV.KPH_TO_MS)
  state.receive(report(1,metadata=0,h=56), START + 150_000_000)
  assert state.active and state.set_speed_mps == pytest.approx(56 * CV.KPH_TO_MS)
  assert state._speed_raw == 56


def test_same_report_units_take_precedence_and_explicit_unknown_does_not_fallback():
  for metadata, expected in ((0x12,False),(0x13,True),(0x10,None)):
    state = CruiseHud(DBC)
    state.units.receive(unit_data(True), START)
    state.receive(report(metadata=metadata), START)
    assert state.unit_imperial is expected
    assert state.unit_source == ('can1' if expected is not None else None)


def test_legacy_unit_expiry_does_not_invalidate_acc_transport():
  state = CruiseHud(DBC)
  state.units.receive(unit_data(True), START)
  for counter in range(12):
    now = START + counter * 50_000_000
    state.expire(now)
    state.receive(report(counter,metadata=0), now)
    assert state.transport_valid and state.active
    assert (state.set_speed_mps is None) == (now - START >= UNIT_TIMEOUT_NS)
  state.units.receive(unit_data(False), now + 1)
  assert state.set_speed_mps == pytest.approx(80 * CV.KPH_TO_MS)


def test_format_switch_and_unknown_extensions_do_not_fault_or_reuse_old_units():
  state = CruiseHud(DBC)
  state.units.receive(unit_data(False), START)
  for counter, metadata, unit in ((0,0,False),(1,0x13,True),(2,0xF3,None),(3,0x10,None),(4,0x12,False)):
    state.receive(report(counter,metadata=metadata), START + counter * 10_000_000)
    assert state.transport_valid and state.active
    assert state.unit_imperial is unit
    assert (state.set_speed_mps is None) == (unit is None)


@pytest.mark.parametrize('field,value', [('HUD_RESERVED_HIGH_RAW',7), ('HUD_RESERVED_METADATA_RAW',3),
                                        ('HUD_RESERVED_TAIL_RAW',0xFEDCBA)])
def test_dbc_extension_fields_are_ignored(field, value):
  state = CruiseHud(DBC)
  values = {'CRUISE_ON':1, 'GREEN':1, 'MODE_RAW':3, 'H_RAW':80,
            'HUD_FORMAT_VERSION':1, 'H_UNIT_VALID':1, 'H_UNIT_IMPERIAL_RAW':1, field:value}
  data = bytearray(CANPacker(DBC).make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)[1])
  data[0] = defender_crc(data[1:5])
  state.receive(bytes(data), START)
  assert state.transport_valid and state.active and state.unit_imperial is True
  assert state.set_speed_mps == pytest.approx(80 * CV.MPH_TO_MS)


def test_metadata_corruption_duplicates_reorder_and_future_input():
  state = CruiseHud(DBC)
  state.receive(report(15,metadata=0x12), START)
  state.receive(report(0,metadata=0x13,h=35), START + 50_000_000)
  assert state.set_speed_mps == pytest.approx(35 * CV.MPH_TO_MS)
  for counter in (0,15):
    state.receive(report(counter,metadata=0x12,h=80), START + 100_000_000)
    assert state.set_speed_mps == pytest.approx(35 * CV.MPH_TO_MS)
  state.receive(report(1,metadata=0x12,h=80), START - 1)
  assert state.set_speed_mps == pytest.approx(35 * CV.MPH_TO_MS)
  data = bytearray(report(1,metadata=0x13))
  data[4] ^= 1
  state.receive(bytes(data), START + 150_000_000)
  assert not state.transport_valid and state.set_speed_mps is None


def test_unit_decoder_uses_dbc_signal_position_and_address(tmp_path):
  source = (Path(DBC_PATH) / f'{DBC}.dbc').read_text()
  source = source.replace('BO_ 318 DisplayUnits:', 'BO_ 319 DisplayUnits:').replace('DISPLAY_UNIT_IMPERIAL_RAW : 23|1', 'DISPLAY_UNIT_IMPERIAL_RAW : 31|1')
  path = tmp_path / 'moved_units.dbc'
  path.write_text(source)
  state = DisplayUnits(str(path))
  assert state.message.address == 319
  state.receive(bytes.fromhex('00 00 80 00 00 00 00 00'), START)
  assert state.imperial is False
  state.receive(bytes.fromhex('00 00 00 80 00 00 00 00'), START + 1)
  assert state.imperial is True
  state.receive(bytes(8), START + 1)
  assert state.imperial is None

  state.receive(unit_data(False), START)
  assert state.imperial is None  # Older data cannot resolve a same-time conflict.
  state.receive(bytes(7), START + 2)
  assert state.imperial is None


@pytest.mark.parametrize('flags', range(0, 256, 16))
@pytest.mark.parametrize('mode', range(8))
def test_active_override_and_gray_hold_require_exact_known_combinations(flags, mode):
  state = CruiseHud(DBC)
  state.receive(report(flags=flags, mode=mode), START)
  assert state.transport_valid
  assert state.lateral_hold == ((flags, mode) in ((0x50, 6), (0x00, 6), (0x00, 0), (0xD0, 6)))
  expected_active = (True if (flags, mode) in ((0x30, 3), (0xB0, 6)) else
                     False if (flags, mode) in ((0x80, 0), (0xC0, 0), (0xC0, 6)) else None)
  assert state.active is expected_active
  if state.lateral_hold:
    assert state.active is None and state.set_speed_mps is None
    state.receive(bytes(8), START + 1)
    assert not state.lateral_hold and not state.transport_valid
