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
  feed(linked, 5_001, 0x24, 0, bytes(8))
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
  assert not linked[1].get_controls_allowed_lateral()  # Explicit LKAS OFF wins.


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
  # A genuine LKAS OFF/ON remains a driver request when ACC is already on.
  feed(linked, 20_001, 0x24, 0, bytes(8))
  feed(linked, 30_001, 0x24, 0, ON)
  assert linked[1].get_controls_allowed_lateral()
  feed(linked, 40_001, 0x1FB, 1, bytes(8))
  feed(linked, 50_001, 0x1FB, 1, hud(1, 0x30, 3))
  feed(linked, 60_001, 0x24, 0, ON)
  assert not linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('settings', [0, AE.ENABLE_MADS, AE.ENABLE_MADS | AE.MADS_PAUSE_LATERAL_ON_BRAKE,
                                     LINKED | AE.MADS_PAUSE_LATERAL_ON_BRAKE])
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


@pytest.mark.parametrize(('flags', 'mode'), [(0x00, 6), (0x50, 6), (0xB0, 6), (0xD0, 6), (0xC0, 0)])
def test_unknown_semantics_preserve_lkas_but_need_a_new_valid_acc_edge(linked, flags, mode):
  arm(linked)
  interface, safety = linked
  feed(linked, 60_001, 0x1FB, 1, hud(2, flags, mode))
  assert interface.CS.out.cruiseState.available
  assert not interface.CS.out.cruiseState.enabled
  assert not safety.get_controls_allowed_lateral()
  # A held button and recovery directly into ON cannot restore the cancelled request.
  feed(linked, 65_001, 0x24, 0, ON)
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
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0x50, 6))
  for count, us in ((8, 70_001), (14, 80_001), (15, 90_001)):
    feed(linked, us, 0x1FB, 1, hud(count, 0xC0, 6))
  feed(linked, 100_001, 0x1FB, 1, hud(0, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available and linked[1].get_controls_allowed_lateral()


def test_lkas_request_during_unknown_cannot_survive_recovery_on(linked):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0x50, 6))
  feed(linked, 65_001, 0x24, 0, bytes(8))
  feed(linked, 66_001, 0x24, 0, ON)
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0x30, 3))
  assert linked[0].CS.out.cruiseState.available and linked[0].CS.out.blockPcmEnable
  assert not linked[1].get_controls_allowed_lateral()
  # A fresh explicit request made after known ON is still accepted.
  feed(linked, 80_001, 0x24, 0, bytes(8))
  feed(linked, 90_001, 0x24, 0, ON)
  assert linked[1].get_controls_allowed_lateral()


def test_explicit_lkas_off_during_unknown_wins_over_later_acc(linked):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0x50, 6))
  feed(linked, 65_001, 0x24, 0, bytes(8))
  feed(linked, 70_001, 0x1FB, 1, hud(3, 0xC0, 6))
  feed(linked, 80_001, 0x1FB, 1, hud(4, 0x30, 3))
  assert not linked[0].CS.out.cruiseState.available and not linked[1].get_controls_allowed_lateral()


@pytest.mark.parametrize('fault', ['crc', 'hud_timeout', 'button_timeout'])
def test_transport_fault_still_revokes_lkas_authorization_after_unknown(linked, fault):
  arm(linked)
  feed(linked, 60_001, 0x1FB, 1, hud(2, 0x50, 6))
  if fault == 'crc':
    feed(linked, 70_001, 0x1FB, 1, bytes(8))
    now = 80_001
  elif fault == 'hud_timeout':
    feed(linked, 260_001, 0x24, 0, ON)
    now = 270_001
  else:
    for counter, us in ((3, 200_001), (4, 300_001), (5, 310_001)):
      feed(linked, us, 0x1FB, 1, hud(counter, 0x50, 6))
    now = 320_001
  assert not linked[0].CS.out.cruiseState.available
  assert not linked[1].get_controls_allowed_lateral()
  # Even known OFF->ON cannot resurrect a button whose authorization expired.
  feed(linked, now, 0x1FB, 1, hud(6, 0xC0, 6))
  feed(linked, now + 5_000, 0x24, 0, ON)
  feed(linked, now + 10_000, 0x1FB, 1, hud(7, 0x30, 3))
  assert not linked[0].CS.out.cruiseState.available
  assert not linked[1].get_controls_allowed_lateral()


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
  feed(linked, 5_001, 0x24, 0, bytes(8))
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
  assert not safety.get_controls_allowed_lateral()
