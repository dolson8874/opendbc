"""Offline menu request and CAN packing checks; no sender or hardware access."""
import itertools

import pytest

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import create_hud_command_defender
from opendbc.car.landrover.oem_warning_test import CANCEL, LEGACY_IDLE, START, MAX_DURATION_NS, WarningTestCommand, WarningTestRequest
from opendbc.car.landrover.values import CanBus


def crc(data):
  result = 0
  for byte in data:
    result ^= byte
    for _ in range(8):
      result = ((result << 1) ^ (0x1d if result & 128 else 0)) & 255
  return result ^ 0xcc


def legacy(packer, enable, active, counter, left, right):
  values = {'Lkas_checksum': 0, 'counter': counter, 'EnAngle': active,
            'lane_left': left, 'lane_right': right, 'Engaged': enable}
  data = packer.make_can_msg('HUD_OP_TO_FLEXRAY', CanBus.CAN2FLEXRAY, values)[1]
  values['Lkas_checksum'] = crc(data[1:5])
  return packer.make_can_msg('HUD_OP_TO_FLEXRAY', CanBus.CAN2FLEXRAY, values)


def test_default_and_unsupported_packets_match_legacy_bytes():
  p = CANPacker('landrover_defender_2023')
  for counter, enable, active, lanes in itertools.product(range(256), (False, True), (False, True), ((0, 0), (1, 2), (7, 7))):
    args = (enable, active, counter, *lanes)
    expected = legacy(p, *args)
    assert create_hud_command_defender(p, *args) == expected
    assert create_hud_command_defender(p, *args, warning_test=WarningTestCommand(START, 123)) == expected


@pytest.mark.parametrize('operation', [LEGACY_IDLE, CANCEL, START])
@pytest.mark.parametrize('request_number', [0, 1, 127, 255])
def test_wire_layout_crc_and_unrelated_fields(operation, request_number):
  p = CANPacker('landrover_defender_2023')
  original = legacy(p, True, False, 29, 3, 5)
  actual = create_hud_command_defender(p, True, False, 29, 3, 5,
                                     warning_test=WarningTestCommand(operation, request_number), warning_test_supported=True)
  msg = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
  assert actual[0] == msg.address == 0x1f9 and actual[2] == CanBus.CAN2FLEXRAY
  data = actual[1]
  assert len(data) == 8 and data[2] == operation and data[4] == request_number
  assert data[0] == crc(data[1:5])
  assert all(data[i] == original[1][i] for i in (1, 3, 5, 6, 7))
  for name in ('WARNING_TEST_COMMAND', 'WARNING_TEST_REQUEST'):
    assert msg.sigs[name].get_raw_value(data) == (operation if name.endswith('COMMAND') else request_number)


@pytest.mark.parametrize('operation,request_number', [(1, 0), (0x12, 0), (0x21, 0), (True, 0), (START, -1), (START, 256), (START, True), (START, 1.0)])
def test_bad_fields_rejected(operation, request_number):
  with pytest.raises(ValueError):
    WarningTestCommand(operation, request_number)


def test_packer_requires_explicit_support_and_validated_command():
  p = CANPacker('landrover_defender_2023')
  with pytest.raises(ValueError):
    create_hud_command_defender(p, False, False, 1, 0, 0, warning_test={}, warning_test_supported=True)
  with pytest.raises(ValueError):
    create_hud_command_defender(p, False, False, 1, 0, 0, warning_test_supported=1)


def test_no_default_start_or_recovered_guard_restart():
  r = WarningTestRequest()
  assert not r.start(0)
  assert r.command(1) == WarningTestCommand()
  assert r.command(2, supported=True, allowed=True).operation == CANCEL
  assert r.start(3, supported=True, allowed=True)
  assert r.command(4, supported=True, allowed=True).operation == START
  assert r.command(5, supported=True, allowed=False).operation == CANCEL
  assert r.command(6, supported=True, allowed=True).operation == CANCEL
  assert r.request == 1
  assert r.start(7, supported=True, allowed=True) and r.request == 2


def test_repeated_clicks_heartbeat_and_exact_absolute_expiry():
  r = WarningTestRequest()
  assert r.start(10, supported=True, allowed=True)
  deadline = r.deadline
  for n in range(1, 75):
    now = 10 + n * 40_000_000
    assert not r.start(now, supported=True, allowed=True)
    assert r.command(now, supported=True, allowed=True) == WarningTestCommand(START, 1)
    assert r.deadline == deadline
  assert r.command(10 + MAX_DURATION_NS, supported=True, allowed=True) == WarningTestCommand(CANCEL, 1)
  assert r.reason == 'EXPIRED'
  assert r.command(10 + MAX_DURATION_NS + 1, supported=True, allowed=True).operation == CANCEL


def test_cancel_support_loss_reset_and_number_wrap():
  r = WarningTestRequest()
  assert r.start(0, supported=True, allowed=True)
  r.cancel()
  assert r.command(1, supported=True, allowed=True) == WarningTestCommand(CANCEL, 1)
  assert r.start(2, supported=True, allowed=True)
  assert r.command(3, supported=False, allowed=True) == WarningTestCommand()
  assert r.command(4, supported=True, allowed=True).operation == CANCEL
  assert WarningTestRequest().command(5, supported=True, allowed=True) == WarningTestCommand(CANCEL, 0)
  for n in range(254):
    assert r.start(6 + n, supported=True, allowed=True)
    r.cancel()
  assert r.request == 0


def test_regressing_clock_and_invalid_inputs_cancel_without_resume():
  r = WarningTestRequest()
  assert r.start(100, supported=True, allowed=True)
  assert r.command(99, supported=True, allowed=True).operation == CANCEL
  assert r.reason == 'CLOCK_RESET'
  assert r.command(101, supported=True, allowed=True).operation == CANCEL
  for value in (-1, 1.0, True, None):
    assert r.start(102, supported=True, allowed=True)
    with pytest.raises(ValueError):
      r.command(value, supported=True, allowed=True)
    assert r.deadline is None
  assert r.start(102, supported=True, allowed=True)
  with pytest.raises(ValueError):
    r.command(103, supported=True, allowed=1)
  assert r.deadline is None
