"""Raw encoding checks; these values do not define pedal percent or validity."""
import pytest

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.can.parser import CANParser
from opendbc.car.landrover.landrovercan import defender_crc


DBC_NAME = 'landrover_defender_2023'


@pytest.mark.parametrize('raw', [0, 63, 64, 127, 128, 129, 154, 255])
def test_independent_wire_boundaries_preserve_the_high_bit(raw):
  message = DBC(DBC_NAME).name_to_msg['GasPedal']
  # Independent wire fixture: upper pedal bit belongs to the same raw byte.
  data = bytearray([0, 9, raw, 0, 0, 0, 0, 0])
  data[0] = defender_crc(data[1:3]) ^ 0xcc ^ 0x12
  parser = CANParser(DBC_NAME, [('GasPedal', 50)], 0)
  assert parser.update([(1_000_000_000, [(message.address, data, 0)])]) == {message.address}
  assert parser.vl['GasPedal']['GasPedalPos'] == raw
  assert parser.vl['GasPedal']['Counter'] == 9
  assert parser.vl['GasPedal']['CheckSum'] == data[0]


def test_all_raw_encodings_roundtrip_without_overlapping_checksum_or_counter():
  message = DBC(DBC_NAME).name_to_msg['GasPedal']
  packer = CANPacker(DBC_NAME)
  parser = CANParser(DBC_NAME, [('GasPedal', 50)], 0)
  for raw in range(256):
    counter = raw % 16
    address, data, bus = packer.make_can_msg('GasPedal', 0, {'GasPedalPos': raw, 'Counter': counter, 'CheckSum': 0x5a})
    assert address == message.address and bus == 0
    assert data == bytes([0x5a, counter, raw, 0, 0, 0, 0, 0])
    assert parser.update([(1_000_000_000 + raw * 20_000_000, [(address, data, bus)])]) == {message.address}
    assert parser.vl['GasPedal']['GasPedalPos'] == raw
    assert parser.vl['GasPedal']['Counter'] == counter
    assert parser.vl['GasPedal']['CheckSum'] == 0x5a
