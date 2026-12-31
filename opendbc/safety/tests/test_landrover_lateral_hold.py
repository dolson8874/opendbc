"""Non-enabling HUD reports can retain only an existing linked lateral session."""
import pytest

from opendbc.car.landrover.values import LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.test_landrover_acc_linked import linked as linked, arm, ON, BRAKE
from opendbc.safety.tests.test_landrover_cruise_hud import feed, hud


@pytest.mark.parametrize('flags,hud_mode', ((0x00, 0), (0x00, 6), (0x50, 6), (0xD0, 6), (0xB0, 6)))
@pytest.mark.parametrize('mode', (0, 1, 2))
@pytest.mark.parametrize('uem', (False, True))
def test_override_and_gray_hold_honor_brake_and_explicit_button_off(linked, flags, hud_mode, mode, uem):
  interface, safety = linked
  alt = AE.ENABLE_MADS | (AE.MADS_PAUSE_LATERAL_ON_BRAKE if mode == 1 else
                         AE.MADS_DISENGAGE_LATERAL_ON_BRAKE if mode == 2 else 0)
  interface.CP.alternativeExperience = alt
  if not uem:
    interface.CP.flags |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
    param = interface.CP.safetyConfigs[0].safetyParam | LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
    interface.CP.safetyConfigs[0].safetyParam = param
    assert safety.set_safety_hooks(interface.CP.safetyConfigs[0].safetyModel.raw, param) == 0
    safety.init_tests()
  safety.mads_apply_alternative_experience(alt)
  if uem:
    arm(linked)
  else:
    feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
    feed(linked, 5_001, 0x24, 0, bytes(8))
    feed(linked, 10_001, 0x24, 0, ON)
    feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  feed(linked, 60_001, 0x1FB, 1, hud(2, flags, hud_mode))
  assert interface.CS.cruise_hud.lateral_hold == (flags != 0xB0)
  assert interface.CS.out.cruiseState.enabled == (flags == 0xB0)
  assert safety.get_controls_allowed_lateral()
  assert bool(safety.get_controls_allowed()) == (flags == 0xB0)
  feed(linked, 70_001, 0x84, 0, BRAKE)
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)
  feed(linked, 80_001, 0x84, 0, bytes(8))
  assert bool(safety.get_controls_allowed_lateral()) == (mode != 2)
  if flags == 0xB0 and mode == 2:
    # Braking already disabled steering. A valid button toggle in active ACC
    # now enables it; toggle once more to exercise an actual explicit OFF.
    feed(linked, 85_001, 0x24, 0, bytes(8))
    assert safety.get_controls_allowed_lateral()
    feed(linked, 90_001, 0x24, 0, ON)
  else:
    feed(linked, 90_001, 0x24, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 110_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert not safety.get_controls_allowed_lateral()  # Normal return cannot undo explicit OFF.


@pytest.mark.parametrize('flags,hud_mode', ((0x00, 0), (0x00, 6), (0x50, 6), (0xD0, 6), (0xB0, 6)))
def test_startup_hold_or_override_and_recovery_on_do_not_create_a_request(linked, flags, hud_mode):
  feed(linked, 1, 0x1FB, 1, hud(0, flags, hud_mode))
  # The first button observation is initialization, not an explicit toggle.
  feed(linked, 5_001, 0x24, 0, ON)
  feed(linked, 10_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xC0, 6))
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('fault', ('crc', 'hud_timeout', 'button_timeout', 'unknown'))
def test_hold_never_masks_invalid_input_or_extends_freshness(linked, fault):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xB0, 6))
  if fault == 'crc':
    feed(linked, 70_001, 0x1FB, 1, bytes(8))
  elif fault == 'hud_timeout':
    feed(linked, 260_001, 0x24, 0, ON)
  elif fault == 'unknown':
    feed(linked, 70_001, 0x1FB, 1, hud(3, 0xD0, 5))
  else:
    for counter, us in ((3, 200_001), (4, 300_001), (5, 310_001)):
      feed(linked, us, 0x1FB, 1, hud(counter, 0xB0, 6))
  assert not linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('flags', range(0, 256, 16))
@pytest.mark.parametrize('mode', range(8))
def test_only_known_exact_combinations_retain_an_authorized_session(linked, flags, mode):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, flags, mode))
  known = (flags, mode) in ((0x00, 0), (0x00, 6), (0x30, 3), (0x80, 0), (0xC0, 0), (0xC0, 6), (0x50, 6), (0xB0, 6), (0xD0, 6))
  assert bool(linked[1].get_controls_allowed_lateral()) == known
