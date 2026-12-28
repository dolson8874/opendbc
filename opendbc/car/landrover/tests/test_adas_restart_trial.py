"""DBC/semantic PC input tests; no transport or M63 modification occurs."""
from dataclasses import replace

import pytest
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.adas_restart_trial import AdasRestartTrial, RestartContext, restart_supported
from opendbc.car.landrover.landrovercan import defender_adas_crc8


PACKER = CANPacker('landrover_defender_2023')


def context(**kwargs):
  return replace(RestartContext(1, 100, 10_000, True, True, (True,) * 4, False, False, True, True, 0), **kwargs)


def button(down, counter=0):
  address, data, _ = PACKER.make_can_msg('ADAS', 0, {'ADAS_BTN': down, 'COUNTER': counter})
  return address, bytes([defender_adas_crc8(data[1])]) + data[1:]


def fixture():
  x = AdasRestartTrial(max_age_ns=200, request_bound_ns=100, enable_fixture=True)
  assert x.arm(100, context())
  return x


def receive(x, down, now, *, counter=0, ctx=None, received=None, **kwargs):
  address, data = button(down, counter)
  return x.receive(address, 0, data, now if received is None else received, now, ctx or context(), **kwargs)


def test_initial_press_held_release_press_and_busy_do_not_extend_or_replace():
  x = fixture()
  assert receive(x, 1, 101) is None
  assert receive(x, 1, 102) is None
  assert receive(x, 0, 103) is None
  first = receive(x, 1, 104, counter=7)  # Observed counter jumps must not defeat an edge.
  assert first.ordinal == 1 and first.deadline_ns == 204
  assert first.field.endswith('CRUISE_CONTEXT_M63_RAW')
  for now, down in ((105, 1), (106, 0), (107, 1)):
    assert receive(x, down, now) == first
  assert x.tick(204, context()) is None and not x.armed
  assert receive(x, 0, 205) is None
  assert receive(x, 1, 206) is None


@pytest.mark.parametrize('change', [dict(acc_active=False), dict(drive_selected=False), dict(driver_gas=True),
                                   dict(driver_brake=True), dict(inputs_valid=False), dict(panda_ready=False),
                                   dict(wheels_stopped=(True, True, True, False)), dict(wheels_stopped=(True,) * 3),
                                   dict(driver_gas=None), dict(acc_active=1), dict(m63_raw=1), dict(m63_raw=None)])
def test_context_changes_withdraw_intent_and_never_auto_rearm(change):
  x = fixture()
  receive(x, 0, 101)
  assert receive(x, 1, 102)
  assert x.tick(103, context(**change)) is None
  assert not x.armed
  assert receive(x, 0, 104) is None and receive(x, 1, 105) is None


@pytest.mark.parametrize('case', ['gap', 'clock', 'epoch', 'stale', 'future', 'prearm', 'invalid', 'crc', 'dlc', 'old', 'conflict'])
def test_bad_input_cancels_without_recovery_request(case):
  x = fixture()
  receive(x, 0, 101)
  address, data = button(1, 7)
  now, stamp, ctx, valid = 102, 102, context(), True
  if case == 'gap': now = stamp = 301
  elif case == 'clock': now = stamp = 100
  elif case == 'epoch': ctx = context(source_epoch=2)
  elif case == 'stale': ctx = context(valid_until_ns=102)
  elif case == 'future': stamp = 103
  elif case == 'prearm': stamp = 99
  elif case == 'invalid': valid = False
  elif case == 'crc': data = bytes([data[0] ^ 1]) + data[1:]
  elif case == 'dlc': data = data[:-1]
  elif case == 'old': stamp = 100
  elif case == 'conflict': stamp = 101
  assert x.receive(address, 0, data, stamp, now, ctx, valid=valid) is None
  assert not x.armed
  assert receive(x, 1, 400) is None


def test_duplicate_and_other_bus_id_do_not_manufacture_release_or_press():
  x = fixture()
  address, data = button(0)
  assert x.receive(address, 1, data, 101, 101, context()) is None and x.last is None
  assert x.receive(address + 1, 0, data, 101, 101, context()) is None and x.last is None
  assert receive(x, 0, 102) is None
  assert receive(x, 0, 103, received=102) is None and x.reason == 'DUPLICATE'
  assert receive(x, 1, 104)


@pytest.mark.parametrize('firmware', [(2, 0, 0, n) for n in range(12)] + [None, (9, 9, 9, 99)])
def test_current_firmware_cannot_arm_even_with_valid_vehicle_context(firmware):
  x = AdasRestartTrial(max_age_ns=200, request_bound_ns=100)
  assert restart_supported(firmware) is False
  assert not x.arm(100, context(), firmware=firmware)
  assert x.reason == 'UNSUPPORTED_FIRMWARE'
  assert receive(x, 0, 101) is None and receive(x, 1, 102) is None


def test_deadline_cannot_exceed_input_evidence():
  x = fixture()
  ctx = context(valid_until_ns=150)
  receive(x, 0, 101, ctx=ctx)
  assert receive(x, 1, 102, ctx=ctx).deadline_ns == 150
  assert x.tick(150, context()) is None


@pytest.mark.parametrize('value', [0, -1, True, 1.0, None])
def test_explicit_fixture_timings_required(value):
  with pytest.raises(ValueError):
    AdasRestartTrial(max_age_ns=value, request_bound_ns=100)


def test_attempt_consumed_before_output_uncertainty_and_requires_new_explicit_arm():
  x = fixture()
  receive(x, 0, 101);first = receive(x, 1, 102)
  assert x.take_attempt(103, context()) == first
  assert not x.armed and x.reason == 'ATTEMPT_CONSUMED'
  assert x.take_attempt(104, context()) is None
  assert receive(x, 0, 105) is None and receive(x, 1, 106) is None
  assert x.arm(107, context())
  assert receive(x, 1, 108) is None  # New arm cannot inherit an old release.
  receive(x, 0, 109)
  assert receive(x, 1, 110).ordinal != first.ordinal


def test_original_m63_one_retires_pending_without_waiting_for_a_future_zero():
  x = fixture();receive(x, 0, 101);assert receive(x, 1, 102)
  assert x.take_attempt(103, context(m63_raw=1)) is None
  assert not x.armed
  assert receive(x, 0, 104) is None and receive(x, 1, 105) is None
