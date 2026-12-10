import pytest

from opendbc.safety.tests.test_landrover_cruise_hud import bench as bench, feed, hud
from opendbc.safety.tests.test_landrover_acc_linked import linked as linked


@pytest.mark.parametrize('metadata', range(256))
def test_host_and_native_safety_accept_extensions_with_the_same_core(bench, metadata):
  interface, safety = bench
  feed(bench, 1, 0x1FB, 1, hud(0, 0x80, 0, reserved=metadata))
  actual = feed(bench, 50_001, 0x1FB, 1, hud(1, 0x30, 3, reserved=metadata))
  valid = True
  assert interface.CS.cruise_hud.transport_valid == valid
  assert actual[0] == actual[2] == valid
  assert bool(safety.get_controls_allowed()) == valid


def test_same_format_unit_changes_do_not_change_linked_lkas_permission(linked):
  _, safety = linked
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6, reserved=0x12))
  feed(linked, 10_001, 0x24, 0, bytes(8))
  feed(linked, 20_001, 0x24, 0, bytes(7) + b'\x20')
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3, reserved=0x12))
  assert safety.get_controls_allowed_lateral()
  for counter, metadata in enumerate((0x13, 0xF3, 0x01, 0x10, 0x1F, 0x12), start=2):
    feed(linked, 50_001 + counter * 10_000, 0x1FB, 1, hud(counter, 0x30, 3, reserved=metadata))
    assert safety.get_controls_allowed_lateral()
  feed(linked, 120_001, 0x24, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()


def test_format_changes_do_not_enable_startup_on_or_rearm_after_timeout(bench):
  interface, safety = bench
  for counter, metadata in enumerate((0, 0x13, 0xF3, 0x10)):
    active, blocked, allowed = feed(bench, 1 + counter * 10_000, 0x1FB, 1, hud(counter, 0x30, 3, reserved=metadata))
    assert active and blocked and not allowed
  feed(bench, 40_001, 0x1FB, 1, hud(4, 0xC0, 6, reserved=0xFF))
  assert feed(bench, 50_001, 0x1FB, 1, hud(5, 0x30, 3, reserved=0x13))[2]
  assert feed(bench, 60_001, 0x1FB, 1, hud(6, 0x30, 3, reserved=0xF3)) == (True, True, True)
  assert interface.CS.cruise_hud.set_speed_mps is None
  active, blocked, allowed = feed(bench, 260_001, 0x1FB, 1, hud(7, 0x30, 3, reserved=0x13))
  assert active and blocked and not allowed
  assert interface.CS.cruise_hud.unit_imperial is True
  assert not safety.get_controls_allowed()


@pytest.mark.parametrize('extension',
                         [bytes([high << 5, 0, 0x12, 0, 0, 0]) for high in range(8)] +
                         [bytes([0, 0, 0x1F]) + (1 << bit).to_bytes(3, 'big') for bit in range(24)] +
                         [bytes.fromhex('E0 00 1F FF FF FF')])
def test_reserved_high_and_tail_bytes_do_not_disarm_or_change_known_core(bench, extension):
  from opendbc.car.landrover.landrovercan import defender_crc

  for counter, flags, mode in ((0,0xC0,6),(1,0x30,3),(2,0x30,3)):
    data = bytearray(hud(counter, flags, mode))
    data[2] |= extension[0]
    data[4:] = extension[2:]
    data[0] = defender_crc(data[1:5])
    active, blocked, allowed = feed(bench, 1 + counter * 50_000, 0x1FB, 1, bytes(data))
    assert active == allowed == (counter != 0)
    assert blocked == (counter != 1)


@pytest.mark.parametrize('byte,bit', [(2,5), (2,6), (2,7)] + [(4,bit) for bit in range(8)])
def test_extension_changes_inside_crc_coverage_still_need_valid_crc(bench, byte, bit):
  feed(bench, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  assert feed(bench, 50_001, 0x1FB, 1, hud(1, 0x30, 3))[2]
  data = bytearray(hud(2, 0x30, 3))
  data[byte] ^= 1 << bit  # Deliberately retain the old CRC.
  assert feed(bench, 100_001, 0x1FB, 1, bytes(data)) == (False, True, False)
