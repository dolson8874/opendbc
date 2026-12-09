import pytest

from opendbc.can.dbc import DBC


RADAR = DBC('landrover_defender_radar_can1')


@pytest.mark.parametrize('slot', range(40))
@pytest.mark.parametrize('member,name,start,width', [
  (2, 'Q_I17_U11_RAW', 17, 11), (3, 'R_I32_U7_RAW', 32, 7), (4, 'F_I26_RAW', 26, 1),
])
def test_raw_fqr_aliases_preserve_boundaries_and_neighbouring_bits(slot, member, name, start, width):
  message = RADAR.addr_to_msg[0x200 + slot * 16 + member]
  assert message.size == (7 if member == 4 else 8)
  signal = message.sigs[name]
  assert signal.factor == 1 and signal.offset == 0 and not signal.is_signed
  mask = ((1 << width) - 1) << start
  for raw in (0, 1, (1 << width) - 1):
    for neighbours in (0, (1 << (message.size * 8)) - 1):
      word = (neighbours & ~mask) | (raw << start)
      data = word.to_bytes(message.size, 'little')
      assert signal.get_raw_value(data) == (int.from_bytes(data, 'little') >> start) & ((1 << width) - 1) == raw
      assert sum(v << (8 * i) for i, v in enumerate(data)) == word


def test_f0_does_not_imply_constant_q_or_r():
  m2, m3, m4 = (RADAR.addr_to_msg[0x200 + i] for i in (2, 3, 4))
  assert m4.sigs['F_I26_RAW'].get_raw_value(bytes(7)) == 0
  assert [m2.sigs['Q_I17_U11_RAW'].get_raw_value((q << 17).to_bytes(8, 'little')) for q in (1279, 1280)] == [1279, 1280]
  assert [m3.sigs['R_I32_U7_RAW'].get_raw_value((r << 32).to_bytes(8, 'little')) for r in (22, 7)] == [22, 7]
