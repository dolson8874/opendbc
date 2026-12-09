import pytest

from opendbc.can.dbc import DBC

RADAR = DBC('landrover_defender_radar_can1')
HEADER = RADAR.addr_to_msg[0x192].sigs


@pytest.mark.parametrize('payload', [
  bytes(8), bytes([255] * 8),
  bytes.fromhex('0000000080000000'),  # First bit of each overlapping view (bit 39).
  bytes.fromhex('0000000000004000'),  # Last bit of X16 (bit 54).
  bytes.fromhex('0000000000008000'),  # X17 carries across the X16 boundary (bit 55).
  bytes.fromhex('0000000000000080'),  # X25 includes the last bit of the CAN payload.
  bytes.fromhex('0123456789abcdef'),
])
def test_overlapping_header_views_match_independent_little_endian_extraction(payload):
  word = int.from_bytes(payload, 'little')
  for name, width in (('X16_RAW', 16), ('X17_ALT_RAW', 17), ('X25_ALT_RAW', 25)):
    sig = HEADER[name]
    assert sig.get_raw_value(payload) == (word >> 39) & ((1 << width) - 1)
    assert sig.factor == 1 and sig.offset == 0 and not sig.is_signed
  assert HEADER['X16_RAW'].get_raw_value(payload) == HEADER['X17_ALT_RAW'].get_raw_value(payload) & 0xffff
  assert HEADER['X17_ALT_RAW'].get_raw_value(payload) == HEADER['X25_ALT_RAW'].get_raw_value(payload) & 0x1ffff


@pytest.mark.parametrize('before,after,delta', [(12_517_424, 12_517_363, -61), (12_517_369, 12_517_408, 39)])
def test_documented_carries_preserve_alternative_raw_views(before, after, delta):
  # Fixed examples from the 013 handoff; no physical unit or signed encoding is inferred.
  first = (before << 39).to_bytes(8, 'little')
  second = (after << 39).to_bytes(8, 'little')
  assert HEADER['X25_ALT_RAW'].get_raw_value(second) - HEADER['X25_ALT_RAW'].get_raw_value(first) == delta
  assert HEADER['X17_ALT_RAW'].get_raw_value(second) - HEADER['X17_ALT_RAW'].get_raw_value(first) == delta
  assert abs(HEADER['X16_RAW'].get_raw_value(second) - HEADER['X16_RAW'].get_raw_value(first)) > 65000


@pytest.mark.parametrize('bit61', (False, True))
def test_unknown_header_bit_is_independent_of_both_neighbours(bit61):
  sig = RADAR.addr_to_msg[0x191].sigs['BIT61_UNKNOWN_RAW']
  for neighbours in (0, (1 << 60), (1 << 62), (1 << 60) | (1 << 62)):
    payload = (neighbours | (int(bit61) << 61)).to_bytes(8, 'little')
    assert sig.get_raw_value(payload) == bit61
    assert sig.factor == 1 and sig.offset == 0 and not sig.is_signed
