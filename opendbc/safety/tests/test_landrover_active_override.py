"""Normal and green override reports share one active Defender ACC session."""
import pytest

from opendbc.car.can_definitions import CanData
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_landrover_acc_linked import BRAKE, ON, linked as linked
from opendbc.safety.tests.test_landrover_cruise_hud import bench as bench, feed, hud


@pytest.mark.parametrize('duration_us', (249_171, 1_561_639, 8_200_000))
def test_first_override_enables_once_and_normal_return_keeps_same_session(linked, duration_us):
  feed(linked, 1, 0x1FB, 1, hud(0, 0x80, 0))
  feed(linked, 10_001, 0x24, 0, ON)
  active, blocked, permitted = feed(linked, 50_001, 0x1FB, 1, hud(1, 0xB0, 6))
  assert active and not blocked and permitted
  assert linked[1].get_controls_allowed_lateral()
  counter = 2
  for dt in range(50_000, duration_us, 50_000):
    us = 50_001+dt
    active, blocked, permitted = feed(linked, us, 0x1FB, 1, hud(counter & 15, 0xB0, 6))
    counter += 1
    assert active and blocked and permitted and linked[1].get_controls_allowed_lateral()
    if dt % 100_000 == 0:
      feed(linked, us+1, 0x24, 0, ON)
  active, blocked, permitted = feed(linked, 50_001+duration_us, 0x1FB, 1, hud(counter & 15, 0x30, 3))
  assert active and blocked and permitted and linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('start_flags,start_mode', ((0x30, 3), (0xB0, 6)))
@pytest.mark.parametrize('recovery_flags,recovery_mode', ((0x30, 3), (0xB0, 6)))
def test_startup_and_fault_recovery_have_no_enable_without_off(linked, start_flags, start_mode,
                                                            recovery_flags, recovery_mode):
  active, blocked, _ = feed(linked, 1, 0x1FB, 1, hud(0, start_flags, start_mode))
  assert active and blocked and not linked[1].get_controls_allowed_lateral()
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, recovery_flags, recovery_mode))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 60_001, 0x1FB, 1, bytes(8))
  active, blocked, _ = feed(linked, 70_001, 0x1FB, 1, hud(2, recovery_flags, recovery_mode))
  assert active and blocked and not linked[1].get_controls_allowed_lateral()
  feed(linked, 80_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()


def test_explicit_lkas_off_cannot_be_undone_by_override_or_normal_return(linked):
  feed(linked, 1, 0x1FB, 1, hud(0, 0x80, 0))
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0xB0, 6))
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 60_001, 0x24, 0, bytes(8))
  for counter, flags, mode in ((2, 0x30, 3), (3, 0xB0, 6), (4, 0x30, 3)):
    active, blocked, _ = feed(linked, 60_001+counter*20_000, 0x1FB, 1, hud(counter, flags, mode))
    assert active and blocked and not linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('brake_mode', (0, AE.MADS_PAUSE_LATERAL_ON_BRAKE, AE.MADS_DISENGAGE_LATERAL_ON_BRAKE))
def test_new_override_request_while_braking_cannot_wait_for_release(linked, brake_mode):
  linked[1].mads_apply_alternative_experience(AE.ENABLE_MADS | brake_mode)
  feed(linked, 1, 0x1FB, 1, hud(0, 0x80, 0))
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 20_001, 0x84, 0, BRAKE)
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0xB0, 6))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 60_001, 0x84, 0, bytes(8))
  feed(linked, 100_001, 0x1FB, 1, hud(2, 0x30, 3))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 150_001, 0x1FB, 1, hud(3, 0xC0, 6))
  feed(linked, 180_001, 0x1FB, 1, hud(4, 0xB0, 6))
  assert linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('flags,mode', ((0x00, 0), (0x00, 6), (0x50, 6), (0xD0, 6), (0xB0, 3), (0x30, 6)))
def test_unconfirmed_semantics_break_off_to_active_request(linked, flags, mode):
  feed(linked, 1, 0x1FB, 1, hud(0, 0x80, 0))
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, flags, mode))
  active, blocked, _ = feed(linked, 100_001, 0x1FB, 1, hud(2, 0xB0, 6))
  assert active and blocked and not linked[1].get_controls_allowed_lateral()


def test_override_cannot_refresh_freshness_with_duplicate_counter(linked):
  feed(linked, 1, 0x1FB, 1, hud(0, 0x80, 0))
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0xB0, 6))
  feed(linked, 150_001, 0x1FB, 1, hud(1, 0xB0, 6))
  feed(linked, 250_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()
  active, blocked, _ = feed(linked, 260_001, 0x1FB, 1, hud(2, 0xB0, 6))
  assert active and blocked and not linked[1].get_controls_allowed_lateral()


def test_active_override_preserves_native_32bit_time_wrap_handling(linked):
  interface, safety = linked
  start = 0xFFFFFFFF-100_000
  def wrapped(us, address, bus, payload):
    safety.set_timer(us & 0xFFFFFFFF)
    safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, payload))
    return interface.update([(us*1000, [CanData(address, payload, bus)])])[0]
  wrapped(start, 0x1FB, 1, hud(14, 0x80, 0))
  wrapped(start+10_000, 0x24, 0, ON)
  cs = wrapped(start+50_000, 0x1FB, 1, hud(15, 0xB0, 6))
  assert cs.cruiseState.enabled and not cs.blockPcmEnable and safety.get_controls_allowed_lateral()
  cs = wrapped(start+150_000, 0x1FB, 1, hud(0, 0x30, 3))
  assert cs.cruiseState.enabled and cs.blockPcmEnable and safety.get_controls_allowed_lateral()


@pytest.mark.parametrize('flags,mode', ((0x30, 3), (0xB0, 6)))
def test_stock_mads_disabled_profile_does_not_create_mads_permission(bench, flags, mode):
  interface, safety = bench
  assert not interface.CP.alternativeExperience & AE.ENABLE_MADS
  assert feed(bench, 1, 0x1FB, 1, hud(0, 0x80, 0)) == (False, True, False)
  assert feed(bench, 50_001, 0x1FB, 1, hud(1, flags, mode)) == (True, False, True)
  assert not safety.get_controls_allowed_lateral()
  assert feed(bench, 100_001, 0x1FB, 1, hud(2, 0x30, 3)) == (True, True, True)
  assert not safety.get_controls_allowed_lateral()
