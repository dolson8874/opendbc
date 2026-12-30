"""Exact firmware B gate, CRC/flags/freshness, without MCU/CAN hardware."""
import pytest
from opendbc.car.structs import car
from opendbc.safety.tests.test_landrover_warning_runtime import safety as safety, frame, packet, PACKER
from opendbc.safety.tests.test_landrover_adas_hold import prepared


def identity(s, data=None):
  s.safety_rx_hook(packet(0x1fa, 1, bytes.fromhex('2f0200000f000000') if data is None else data))


@pytest.mark.parametrize('flags', range(128))
def test_exact15_b_flags_have_the_same_arm_reserved_contract(safety, flags):
  identity(safety)
  assert bool(safety.safety_tx_hook(frame(0x31, flags))) == ((flags & 0x68) == 8)


@pytest.mark.parametrize('data', [
  '2f0200000d000000', '2f0200000e000000', '2f02000010000000',
  '2f0300000f000000', '2f0201000f000000', '2f0200010f000000', '2f0200000f010000',
])
def test_other_builds_cannot_be_used_for_b(safety, data):
  identity(safety)
  assert safety.safety_tx_hook(frame(0x31, 0x1d))
  identity(safety, bytes.fromhex(data))
  assert not safety.safety_tx_hook(frame(0x31, 0x1d))
  assert safety.safety_tx_hook(frame(0x30, 0x1d))  # Legacy A contract unchanged.


def test_identity_expiry_is_independent_of_fresh_cruise_hud(safety):
  from opendbc.car.landrover.landrovercan import defender_crc
  identity(safety)
  safety.set_timer(3_000_100)
  values = {'CRUISE_OFF': 1, 'GRAY': 1, 'ROLLING_COUNTER': 2, 'H_RAW': 50}
  _, data, _ = PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)
  values['CRC'] = defender_crc(data[1:5])
  safety.safety_rx_hook(packet(*PACKER.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP', 1, values)))
  assert not safety.safety_tx_hook(frame(0x31, 0x1d))
  assert safety.safety_tx_hook(frame(0x30, 0x1d))
  identity(safety)
  assert safety.safety_tx_hook(frame(0x31, 0x1d))


@pytest.mark.parametrize('bad', ['crc', 'length', 'extended', 'stale_hud', 'reset'])
def test_new_b_does_not_weaken_the_existing_transport_checks(safety, bad):
  identity(safety)
  msg = frame(0x31, 0x1d)
  if bad == 'crc':
    msg.data[0] ^= 1
  elif bad == 'length':
    msg.data_len_code = 7
  elif bad == 'extended':
    msg.extended = True
  elif bad == 'stale_hud':
    safety.set_timer(200_100)
  elif bad == 'reset':
    safety.set_safety_hooks(car.CarParams.SafetyModel.landrover, 7)
  assert not safety.safety_tx_hook(msg)
  assert safety.safety_tx_hook(frame(0x20, 0))


def test_build15_keeps_existing_adas_hold_guards(safety):
  prepared(safety, build=15)
  assert safety.safety_tx_hook(frame(0x40, 9, token=1, counter=250))
  assert safety.safety_tx_hook(frame(0x31, 0x1d, token=2, counter=251))
  assert not safety.safety_tx_hook(frame(0x40, 9, token=1, counter=252))


def test_build15_keeps_existing_byte_trial_and_b_preemption(safety):
  from opendbc.safety.tests.test_landrover_byte_trial import context, tx, TRIAL
  for i in range(7):
    context(safety, 100 + i * 40000, build=15)
    assert tx(safety, i + 1)
  context(safety, 280100, build=15)
  assert tx(safety, 8, TRIAL, 1)
  assert safety.safety_tx_hook(frame(0x31, 0x1d, token=2, counter=9))
  assert not tx(safety, 9, TRIAL, 1)
