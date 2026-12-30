"""Native safety admission for the build13 trial, not ECU launch validation."""
import pytest

from opendbc.car.landrover.landrovercan import defender_adas_crc8
from opendbc.safety.tests.test_landrover_warning_runtime import PACKER, packet, frame, safety as _safety


safety = _safety

def receive(s, name, values):
  s.safety_rx_hook(packet(*PACKER.make_can_msg(name, 0, values)))


def button(s, down):
  _, d, _ = PACKER.make_can_msg('ADAS', 0, {'ADAS_BTN': int(down), 'COUNTER': 0})
  receive(s, 'ADAS', {'ADAS_BTN': int(down), 'COUNTER': 0, 'NEW_SIGNAL_1': defender_adas_crc8(d[1])})


def context(s, build=13, counter=2):
  s.safety_rx_hook(packet(0x1fa, 1, bytes([0x2f, 2, 0, 0, build, 0, 0, 0])))
  receive(s, 'GearPRND', {'PRND': 3})
  receive(s, 'WheelSpeedFront', {'SpeedLeft': 0, 'SpeedRight': 0})
  receive(s, 'WheelSpeedRear', {'SpeedLeft': 0, 'SpeedRight': 0})
  receive(s, 'GasPedal_ON', {'GasPedalDriver': 0})
  receive(s, 'StopAndGo', {'BrakeDriver': 0})
  values = {'CRUISE_ON': 1, 'GREEN': 1, 'ROLLING_COUNTER': counter, 'MODE_RAW': 3, 'H_RAW': 50}
  from opendbc.car.landrover.landrovercan import defender_crc
  _, d, _ = PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)
  values['CRC'] = defender_crc(d[1:5])
  s.safety_rx_hook(packet(*PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)))
  s.set_controls_allowed_lateral(False)


def prepared(s, build=13):
  context(s, build)
  assert s.safety_tx_hook(frame(0, 0, counter=246))
  button(s, False)
  button(s, True)


def test_fresh_release_press_and_same_token_forward_heartbeat(safety):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  for count in (254, 3, 7):
    assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=count))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=7))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=11))
  assert safety.safety_tx_hook(frame(0x20, 0))
  button(safety, False)
  button(safety, True)
  assert safety.safety_tx_hook(frame(0x40, 9, token=2, counter=15))


@pytest.mark.parametrize('build', [6, 10, 11, 12, 16])
def test_other_images_never_admit_hold(safety, build):
  prepared(safety, build)
  assert not safety.safety_tx_hook(frame(0x40, 9))


@pytest.mark.parametrize('flags', range(128))
def test_only_09_is_permitted_with_all_other_conditions_valid(safety, flags):
  prepared(safety)
  assert bool(safety.safety_tx_hook(frame(0x40, flags))) == (flags == 9)


@pytest.mark.parametrize('change', ['gear', 'front', 'rear', 'gas', 'brake', 'stale', 'cancel', 'warning'])
def test_invalid_conditions_and_preemption_retire_request(safety, change):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1))
  if change == 'gear': receive(safety, 'GearPRND', {'PRND': 0})
  elif change == 'front': receive(safety, 'WheelSpeedFront', {'SpeedLeft': 1})
  elif change == 'rear': receive(safety, 'WheelSpeedRear', {'SpeedRight': 1})
  elif change == 'gas': receive(safety, 'GasPedal_ON', {'GasPedalDriver': 1})
  elif change == 'brake': receive(safety, 'StopAndGo', {'BrakeDriver': 1})
  elif change == 'stale': safety.set_timer(200100)
  elif change == 'cancel': assert safety.safety_tx_hook(frame(0x20, 0))
  elif change == 'warning': assert safety.safety_tx_hook(frame(0x30, 9, token=2))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=5))


@pytest.mark.parametrize('lateral', [False, True])
def test_adas_admission_and_withdrawal_preserve_existing_lateral_permission(safety, lateral):
  prepared(safety)
  safety.set_controls_allowed_lateral(lateral)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  assert bool(safety.get_controls_allowed_lateral()) == lateral
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=254))
  assert bool(safety.get_controls_allowed_lateral()) == lateral
  receive(safety, 'StopAndGo', {'BrakeDriver': 1})
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=3))
  # Brake/MADS policy may independently withdraw lateral authorization.
  after_brake = safety.get_controls_allowed_lateral()
  assert safety.safety_tx_hook(frame(0x20, 0, counter=7))
  assert safety.get_controls_allowed_lateral() == after_brake


@pytest.mark.parametrize('lateral,enable_angle', [(False, False), (True, False), (True, True), (False, True)])
def test_shared_hud_steering_bit_requires_existing_permission(safety, lateral, enable_angle):
  from opendbc.car.landrover.landrovercan import defender_crc
  prepared(safety)
  safety.set_controls_allowed_lateral(lateral)
  data = bytes([250, 0x40, 9 | (0x80 if enable_angle else 0), 1, 0, 0, 0])
  allowed = safety.safety_tx_hook(packet(0x1f9, 1, bytes([defender_crc(data[:4])]) + data))
  assert bool(allowed) == (not enable_angle or lateral)
  assert bool(safety.get_controls_allowed_lateral()) == lateral


def test_counter_half_wrap_or_backwards_cannot_renew(safety):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=10))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=138))


def test_a_held_button_or_cancel_alone_never_starts(safety):
  context(safety)
  assert safety.safety_tx_hook(frame(0, 0))
  button(safety, True)
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1))


def test_old_token_cannot_resume_after_cancel_and_long_idle_uses_current_counter(safety):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  assert safety.safety_tx_hook(frame(0x20, 0, counter=254))
  button(safety, False)
  button(safety, True)
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=3))
  assert safety.safety_tx_hook(frame(0, 0, counter=180))
  button(safety, False)
  button(safety, True)
  assert safety.safety_tx_hook(frame(0x40, 9, token=2, counter=184))


def test_elapsed_request_lease_blocks_even_when_new_inputs_arrive(safety):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  safety.set_timer(200100)
  context(safety, counter=3)
  button(safety, True)
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=254))


@pytest.mark.parametrize('message', ['GearPRND', 'WheelSpeedFront', 'WheelSpeedRear', 'ADAS'])
def test_malformed_optional_input_withdraws_without_adding_control_rx_checks(safety, message):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  addr, data, bus = PACKER.make_can_msg(message, 0, {})
  safety.safety_rx_hook(packet(addr, bus, data[:7]))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=254))


def test_same_token_remains_valid_over_two_seconds_with_fresh_inputs(safety):
  prepared(safety)
  assert safety.get_rx_checks_len() == 7  # The five observations are not new mandatory checks.
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  for i in range(1, 60):
    safety.set_timer(100 + i * 40000)
    context(safety, counter=(2 + i) % 16)
    button(safety, True)
    assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=(250 + 4 * i) % 256))


def test_warning_events_advance_the_shared_token_history(safety):
  prepared(safety)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  for token in (2, 100, 200):
    assert safety.safety_tx_hook(frame(0x30, 9, token=token, counter=254))
  assert safety.safety_tx_hook(frame(0x20, 0, counter=3))
  button(safety, False)
  button(safety, True)
  assert safety.safety_tx_hook(frame(0x40, 9, token=201, counter=7))


def test_build14_preserves_legacy_hold_profile(safety):
  prepared(safety, 14)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
