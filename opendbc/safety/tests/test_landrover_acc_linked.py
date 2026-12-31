"""Defender-only ACC request validation through the actual C safety hooks."""
import pytest

from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.landrovercan import create_lkas_command_defender
from opendbc.car.landrover.values import CAR, LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_landrover_cruise_hud import feed, hud

LINKED = AE.ENABLE_MADS | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE
ON = bytes(7) + b'\x20'
BRAKE = bytes(2) + b'\x40' + bytes(5)


@pytest.fixture
def linked(monkeypatch):
  monkeypatch.delenv('LANDROVER_CRUISE_HUD_BENCH', raising=False)
  monkeypatch.setenv('REPLAY', '1')
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  cp.flags |= LandroverFlags.DEFENDER_ACC_LINKED.value
  cp.safetyConfigs[0].safetyParam |= LandroverFlags.DEFENDER_ACC_LINKED.value
  cp.alternativeExperience = LINKED
  cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
  safety = libsafety_py.libsafety
  assert safety.set_safety_hooks(cp.safetyConfigs[0].safetyModel.raw, cp.safetyConfigs[0].safetyParam) == 0
  safety.init_tests()
  safety.mads_apply_alternative_experience(LINKED)
  return CarInterface(cp, cp_sp), safety


def arm(linked):
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, ON)
  feed(linked, 10_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()


def test_brake_release_requires_a_new_valid_acc_edge(linked):
  arm(linked)
  feed(linked, 60_001, 0x84, 0, BRAKE)
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 70_001, 0x1FB, 1, hud(2, 0xC0, 6))
  feed(linked, 80_001, 0x84, 0, bytes(8))
  feed(linked, 90_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 100_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 110_001, 0x24, 0, bytes(8))
  feed(linked, 120_001, 0x1FB, 1, hud(4, 0xC0, 6))
  feed(linked, 150_001, 0x1FB, 1, hud(5, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()  # A new ACC request may enable again.


def test_edge_or_button_while_brake_held_cannot_survive_release(linked):
  arm(linked)
  feed(linked, 60_001, 0x84, 0, BRAKE)
  feed(linked, 70_001, 0x1FB, 1, hud(2, 0xC0, 6))
  feed(linked, 80_001, 0x24, 0, bytes(8))
  feed(linked, 90_001, 0x24, 0, ON)
  feed(linked, 100_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 110_001, 0x84, 0, bytes(8))
  feed(linked, 120_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 150_001, 0x1FB, 1, hud(5, 0xC0, 6))
  feed(linked, 180_001, 0x1FB, 1, hud(6, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()


def test_startup_on_and_fault_recovery_do_not_create_requests(linked):
  feed(linked, 1, 0x1FB, 1, hud(0, 0x30, 3))
  feed(linked, 10_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()
  # Either OEM bit transition is one LCA button action. Held reports are not.
  feed(linked, 20_001, 0x24, 0, bytes(8))
  feed(linked, 30_001, 0x24, 0, bytes(8))
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 40_001, 0x1FB, 1, bytes(8))
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  feed(linked, 60_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('settings', [0, LINKED | AE.MADS_PAUSE_LATERAL_ON_BRAKE])
def test_inconsistent_alternative_experience_never_opens_lateral(linked, settings):
  interface, safety = linked
  safety.mads_apply_alternative_experience(settings)
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 10_001, 0x24, 0, bytes(8))
  feed(linked, 20_001, 0x24, 0, ON)
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert not safety.get_controls_allowed_lateral()
  addr, data, bus = create_lkas_command_defender(interface.CC.packer, True, True, 0, 0)
  assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, data))


@pytest.mark.parametrize(('flags', 'mode'), [(0x00, 0), (0x00, 6), (0x50, 5), (0xB0, 5), (0xD0, 6), (0xC0, 1)])
def test_unknown_acc_semantics_only_preserve_an_existing_lateral_session(linked, flags, mode):
  arm(linked)
  interface, safety = linked
  feed(linked, 60_001, 0x1FB, 1, hud(2, flags, mode))
  assert interface.CS.out.cruiseState.available
  assert not interface.CS.out.cruiseState.enabled
  assert not safety.get_controls_allowed()
  assert bool(safety.get_controls_allowed_lateral()) == ((flags, mode) in ((0x00, 0), (0x00, 6), (0xD0, 6)))
  # Unknown ACC is not a new ACC enable, but a fresh button action still
  # switches the established LKAS session off. Another action cannot rearm it.
  feed(linked, 65_001, 0x24, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 66_001, 0x24, 0, ON)
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0x30, 3))
  feed(linked, 80_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert interface.CS.out.cruiseState.available and interface.CS.out.blockPcmEnable
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 90_001, 0x1FB, 1, hud(5, 0xC0, 6))
  feed(linked, 100_001, 0x24, 0, ON)
  feed(linked, 110_001, 0x1FB, 1, hud(6, 0x30, 3))
  assert interface.CS.out.cruiseState.available and not interface.CS.out.blockPcmEnable
  assert safety.get_controls_allowed_lateral()


def test_counter_wrap_after_unknown_can_supply_a_new_acc_request(linked):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xD0, 5))
  for count, us in ((8, 70_001), (14, 80_001), (15, 90_001)):
    feed(linked, us, 0x1FB, 1, hud(count, 0xC0, 6))
  feed(linked, 100_001, 0x1FB, 1, hud(0, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available and linked[1].get_controls_allowed_lateral()


def test_lkas_request_during_unknown_cannot_survive_recovery_on(linked):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xD0, 5))
  feed(linked, 65_001, 0x24, 0, bytes(8))
  feed(linked, 66_001, 0x24, 0, ON)
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available and linked[0].CS.out.blockPcmEnable
  assert not linked[1].get_controls_allowed_lateral()
  # A fresh explicit request made after known ON is still accepted.
  feed(linked, 80_001, 0x24, 0, bytes(8))
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 90_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()


def test_new_acc_after_unknown_works_with_the_oem_lkas_bit_off(linked):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xD0, 5))
  feed(linked, 65_001, 0x24, 0, bytes(8))
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0xC0, 6))
  feed(linked, 80_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available and linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('fault', ['crc', 'hud_timeout', 'button_timeout'])
def test_transport_fault_still_revokes_lkas_authorization_after_unknown(linked, fault):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0xD0, 5))
  if fault == 'crc':
    feed(linked, 70_001, 0x1FB, 1, bytes(8))
    now = 80_001
  elif fault == 'hud_timeout':
    feed(linked, 260_001, 0x24, 0, ON)
    now = 270_001
  else:
    for counter, us in ((3, 200_001), (4, 300_001), (5, 310_001)):
      feed(linked, us, 0x1FB, 1, hud(counter, 0xD0, 5))
    now = 320_001
  assert not linked[0].CS.out.cruiseState.available
  assert not linked[1].get_controls_allowed_lateral()
  # Recovered already-ON plus a first button sample is not a driver request.
  feed(linked, now, 0x1FB, 1, hud(6, 0x30, 3))
  feed(linked, now + 5_000, 0x24, 0, ON)
  feed(linked, now + 10_000, 0x1FB, 1, hud(7, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, now + 20_000, 0x1FB, 1, hud(8, 0xC0, 6))
  feed(linked, now + 30_000, 0x1FB, 1, hud(9, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()


def test_tx_timeout_and_host_mads_state_guard(linked):
  arm(linked)
  interface, safety = linked
  control = structs.CarControl(enabled=True, latActive=True)
  cc_sp = structs.CarControlSP()
  cc_sp.mads.available = cc_sp.mads.active = True
  state = interface.CS.out.as_reader().as_builder()
  state.canValid = True
  interface.CS.out = state.as_reader()
  _, sends = interface.apply(control.as_reader(), cc_sp, 50_001_000)
  assert sends[0][1][3] & 0x80
  safety.set_timer(250_001)
  assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(sends[0][0], sends[0][2], sends[0][1]))
  assert not safety.get_controls_allowed_lateral()
  cc_sp.mads.active = False
  _, sends = interface.apply(control.as_reader(), cc_sp, 260_001_000)
  _, sends = interface.apply(control.as_reader(), cc_sp, 270_001_000)
  assert not sends[0][1][3] & 0x80


def test_wrong_bus_length_duplicate_or_reverse_counter_cannot_request(linked):
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, ON)
  feed(linked, 10_001, 0x24, 0, ON)
  for us, address, bus, data in ((20_001, 0x1FB, 0, hud(1, 0x30, 3)),
                                 (30_001, 0x1FA, 1, hud(1, 0x30, 3)),
                                 (40_001, 0x1FB, 1, hud(1, 0x30, 3)[:-1]),
                                 (50_001, 0x1FB, 1, hud(0, 0x30, 3)),
                                 (60_001, 0x1FB, 1, hud(15, 0x30, 3))):
    feed(linked, us, address, bus, data)
    assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 70_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()


def test_panda_restart_cannot_reuse_old_acc_or_button_on(linked):
  arm(linked)
  safety = linked[1]
  assert safety.set_safety_hooks(structs.CarParams.SafetyModel.landrover, 7) == 0
  safety.mads_apply_alternative_experience(LINKED)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0x30, 3))
  feed(linked, 70_001, 0x24, 0, ON)
  feed(linked, 80_001, 0x1FB, 1, hud(3, 0xC0, 6))
  feed(linked, 90_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert safety.get_controls_allowed_lateral()


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_selected_brake_mode_controls_retention_and_explicit_off(linked, mode):
  interface, safety = linked
  alt = AE.ENABLE_MADS | (AE.MADS_PAUSE_LATERAL_ON_BRAKE if mode == 1 else
                          AE.MADS_DISENGAGE_LATERAL_ON_BRAKE if mode == 2 else 0)
  interface.CP.alternativeExperience = alt
  safety.mads_apply_alternative_experience(alt)
  arm(linked)
  feed(linked, 60_001, 0x84, 0, BRAKE)
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)
  feed(linked, 70_001, 0x1FB, 1, hud(2, 0xC0, 6))
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)
  feed(linked, 80_001, 0x84, 0, bytes(8))
  feed(linked, 90_001, 0x24, 0, ON)
  assert bool(safety.get_controls_allowed_lateral()) == (mode != 2)
  feed(linked, 100_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert safety.get_controls_allowed_lateral()
  feed(linked, 110_001, 0x24, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 120_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 125_001, 0x1FB, 1, hud(5, 0xC0, 6))
  feed(linked, 130_001, 0x1FB, 1, hud(6, 0x30, 3))
  assert safety.get_controls_allowed_lateral()


@pytest.mark.parametrize('button_on', (False, True))
def test_uem_acc_edge_does_not_require_lca_on(linked, button_on):
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, ON if button_on else bytes(8))
  assert linked[0].CS.out.cruiseState.available
  assert not linked[0].CS.out.buttonEvents
  assert not linked[1].get_controls_allowed_lateral()
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 60_001, 0x24, 0, bytes(8) if button_on else ON)
  assert not linked[1].get_controls_allowed_lateral()
  assert [e.pressed for e in linked[0].CS.out.buttonEvents] == [True, False]
  feed(linked, 70_001, 0x24, 0, ON if button_on else bytes(8))
  assert linked[1].get_controls_allowed_lateral()


def test_uem_off_profile_only_accepts_fresh_lca_actions(linked):
  interface, safety = linked
  interface.CP.flags |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
  interface.CP.safetyConfigs[0].safetyParam |= LandroverFlags.DEFENDER_MADS_BUTTON_ONLY.value
  assert safety.set_safety_hooks(interface.CP.safetyConfigs[0].safetyModel.raw, 15) == 0
  safety.init_tests()
  safety.mads_apply_alternative_experience(LINKED)
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, bytes(8))
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  assert not safety.get_controls_allowed_lateral()
  feed(linked, 60_001, 0x24, 0, ON)
  assert safety.get_controls_allowed_lateral()
  feed(linked, 70_001, 0x24, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()


@pytest.mark.parametrize('fault', ('crc', 'hud_timeout', 'duplicate', 'reverse'))
def test_first_set_after_mode0_off_gray_still_requires_valid_transport(linked, fault):
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 0))
  feed(linked, 5_001, 0x24, 0, bytes(8))
  if fault == 'crc':
    feed(linked, 10_001, 0x1FB, 1, bytes(8))
    feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  elif fault == 'hud_timeout':
    feed(linked, 200_001, 0x1FB, 1, hud(1, 0x30, 3))
  else:
    count = 0 if fault == 'duplicate' else 15
    feed(linked, 50_001, 0x1FB, 1, hud(count, 0x30, 3))
  assert not linked[1].get_controls_allowed_lateral()
  if fault in ('duplicate', 'reverse'):
    # A rejected ON did not consume or refresh the last valid inactive report.
    feed(linked, 60_001, 0x1FB, 1, hud(1, 0x30, 3))
    assert linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('mode', (0, 1, 2))
@pytest.mark.parametrize('uem', (False, True))
def test_explicit_stopped_request_respects_the_selected_brake_mode(linked, mode, uem):
  interface, safety = linked
  param = 7 if uem else 15
  assert safety.set_safety_hooks(interface.CP.safetyConfigs[0].safetyModel.raw, param) == 0
  safety.init_tests()
  alt = AE.ENABLE_MADS | (AE.MADS_PAUSE_LATERAL_ON_BRAKE if mode == 1 else
                          AE.MADS_DISENGAGE_LATERAL_ON_BRAKE if mode == 2 else 0)
  safety.mads_apply_alternative_experience(alt)
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, bytes(8))
  feed(linked, 10_001, 0x84, 0, BRAKE)
  assert not safety.get_controls_allowed_lateral()  # Brake alone is never a request.
  feed(linked, 20_001, 0x24, 0, ON)
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)
  feed(linked, 25_001, 0x84, 0, bytes(8))
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)
  feed(linked, 30_001, 0x24, 0, bytes(8))
  assert bool(safety.get_controls_allowed_lateral()) == (mode != 0)
  feed(linked, 35_001, 0x24, 0, ON)
  assert bool(safety.get_controls_allowed_lateral()) == (mode == 0)


@pytest.mark.parametrize('mode', (0, 1, 2))
def test_braked_acc_edge_does_not_create_a_new_session_even_in_remain_active(linked, mode):
  interface, safety = linked
  alt = AE.ENABLE_MADS | (AE.MADS_PAUSE_LATERAL_ON_BRAKE if mode == 1 else
                          AE.MADS_DISENGAGE_LATERAL_ON_BRAKE if mode == 2 else 0)
  safety.mads_apply_alternative_experience(alt)
  feed(linked, 1, 0x1FB, 1, hud(0, 0xC0, 6))
  feed(linked, 5_001, 0x24, 0, ON)
  feed(linked, 10_001, 0x84, 0, BRAKE)
  feed(linked, 20_001, 0x1FB, 1, hud(1, 0x30, 3))
  feed(linked, 30_001, 0x84, 0, bytes(8))
  assert not safety.get_controls_allowed_lateral()
