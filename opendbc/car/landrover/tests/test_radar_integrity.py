"""Integrity and HOST_RX contracts; execution is deferred with the final suite."""
import pytest

from opendbc.car.landrover.radar_dbc import RadarLayout
from opendbc.car.landrover.radar_interface import RadarScanDecoder, SCAN_TIMEOUT_NS
from opendbc.car.landrover.tests.radar_test_messages import crc16, seal_frames

START = 1_000_000_000
PERIOD = 50_000_000
DBC = 'landrover_defender_radar_can1'


def frames(sequence):
  layout = RadarLayout(DBC)
  packets = [(a, (sequence & 15).to_bytes(m.size, 'little'), 1) for a, m in sorted(layout.messages.items())]
  return seal_frames(packets, sequence)


def replace_payload(packets, address, change):
  return [(a, change(bytearray(data)) if a == address else data, bus) for a, data, bus in packets]


def xor_byte(offset):
  def change(data):
    data[offset] ^= 0x10
    return bytes(data)
  return change


@pytest.mark.parametrize('address,offset,reason', [(0x191, 2, 'HEADER_CRC'), (0x202, 3, 'SLOT_CRC'),
                                                  (0x204, 6, 'SLOT_CRC'), (0x205, 7, 'SLOT_CRC')])
def test_corrupt_header_and_all_slot_member_lengths_rejected_then_recover(address, offset, reason):
  decoder = RadarScanDecoder(DBC)
  broken = replace_payload(frames(0), address, xor_byte(offset))
  decoder.update([(START, broken), (START + PERIOD, frames(1))])
  assert decoder.latest is None and decoder.last_result.reason == reason
  decoder.update([(START + 2 * PERIOD, frames(2))])
  assert decoder.latest is not None and decoder.last_result.state == 'complete'


def test_crc_valid_echo_mismatch_is_not_a_complete_publication():
  packets = frames(0)
  values = {a: bytearray(data) for a, data, bus in packets}
  values[0x205][5] ^= 1
  body = b''.join(values[a] for a in range(0x200, 0x205)) + values[0x205][:6]
  values[0x205][6:8] = crc16(body).to_bytes(2, 'little')
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, [(a, bytes(values[a]), bus) for a, _, bus in packets]), (START + PERIOD, frames(1))])
  assert decoder.last_result.reason == 'PUBLICATION_ECHO' and decoder.latest is None


def test_crc_valid_nonzero_index_count_mismatch_rejected():
  packets = frames(0)
  values = {a: bytearray(data) for a, data, bus in packets}
  values[0x190][7] = 1
  body = b''.join(values[a] for a in (0x190, 0x191, 0x193, 0x192, 0x194, 0x195)) + values[0x196][:4]
  values[0x196][4:6] = crc16(body).to_bytes(2, 'little')
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, [(a, bytes(values[a]), bus) for a, _, bus in packets]), (START + PERIOD, frames(1))])
  assert decoder.last_result.reason == 'SLOT_INDEX_COUNT' and decoder.latest is None


def test_m2_m3_and_completion_close_times_are_kept_separately():
  decoder = RadarScanDecoder(DBC)
  packets = frames(0)
  split = next(i for i, f in enumerate(packets) if f[0] == 0x202) + 1
  decoder.update([(START, packets[:split]), (START + 10_000_000, packets[split:]),
                  (START + PERIOD, frames(1)[:1])])
  receipt = decoder.slot_receipt(0)
  assert receipt.member2_ns == START and receipt.member3_ns == START + 10_000_000
  assert receipt.completed_ns == START + 10_000_000 and receipt.closed_ns == START + PERIOD
  assert decoder.slot_estimate(0).mono_time_ns == START
  result = decoder.last_result
  assert result.closed_ns == result.observed_ns == START + PERIOD
  assert result.time_kind == 'next_header'


def test_full_publication_counter_wrap_and_jump_recovery():
  decoder = RadarScanDecoder(DBC)
  for i, sequence in enumerate((254, 255, 0, 1)):
    decoder.update([(START + i * PERIOD, frames(sequence))])
  assert decoder.last_result.state == 'complete'
  # Low nibble remains consecutive, but the protected publication sequence jumps.
  decoder.update([(START + 4 * PERIOD, frames(18)), (START + 5 * PERIOD, frames(19))])
  assert decoder.latest is None and decoder.last_result.reason == 'PUBLICATION_SEQUENCE'
  decoder.update([(START + 6 * PERIOD, frames(20))])
  assert decoder.latest is not None


def test_partial_and_invalid_publications_do_not_become_observed_empty():
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, frames(0)[:-1]), (START + PERIOD, frames(1))])
  assert decoder.latest is None and decoder.last_result.state == 'incomplete'
  assert decoder.last_result.reason == 'MISSING_MEMBERS'


def test_timeout_records_observation_without_inventing_a_closing_header():
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, frames(0))])
  scan = decoder.current
  assert scan.completed_ns == START and scan.closed_ns is None
  observed = START + SCAN_TIMEOUT_NS + 1
  decoder.expire(observed)
  result = decoder.last_result
  assert result.reason == 'SCAN_TIMEOUT' and result.time_kind == 'timeout'
  assert result.start_ns == result.completed_ns == START
  assert result.observed_ns == observed and result.closed_ns is None
  assert scan.closed_ns is None and decoder.latest is None and decoder.slot_receipt(0) is None
  assert result._asdict()['closed_ns'] is None
  decoder.expire(observed + PERIOD)
  assert decoder.last_result is result and decoder.result_counts['SCAN_TIMEOUT'] == 1


def test_bad_header_dlc_records_fault_observation_without_close():
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, frames(0)), (START + PERIOD, [(0x190, b'\x01', 1)])])
  result = decoder.last_result
  assert result.reason == 'HEADER_DLC' and result.time_kind == 'invalid_header'
  assert result.closed_ns is None and result.observed_ns == START + PERIOD
  assert decoder.current is None and decoder.latest is None


def test_counter_failure_has_real_header_boundary_but_no_publication():
  decoder = RadarScanDecoder(DBC)
  decoder.update([(START, frames(0)), (START + PERIOD, frames(2)[:1])])
  result = decoder.last_result
  assert result.reason == 'NEXT_COUNTER' and result.time_kind == 'next_header'
  assert result.closed_ns == result.observed_ns == START + PERIOD
  assert decoder.latest is None
