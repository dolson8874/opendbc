"""Independent wire/DBC checks; no CAN transmission or control inputs."""
from opendbc.can.packer import CANPacker
from opendbc.can.dbc import DBC
from opendbc.car.landrover.oem_warning import OemSteeringWarning, MESSAGE, SOURCE, TIMEOUT_NS
import pytest


def poly(value, width, polynomial):
  for shift in range(value.bit_length() - 1, width - 1, -1):
    if value & (1 << shift):
      value ^= ((1 << width) | polynomial) << (shift - width)
  return value


def frame(cycle=1, requested=True, *, flags=4, c2=(False, False, False), c2_m96=False):
  dbc = DBC('landrover_defender_2023')
  msg = dbc.name_to_msg[MESSAGE]
  values = {'HEADER_FLAGS_RAW': flags, 'CYCLE_COUNTER_RAW': cycle,
            'DRIVER_HANDLE_WARNING_REQUEST_RAW': requested,
            'WARNING_C2_M94_RAW': c2[0], 'WARNING_C2_M95_RAW': c2[1], 'WARNING_C2_M97_RAW': c2[2],
            'WARNING_C2_M96_RAW': c2_m96}
  data = bytearray(CANPacker('landrover_defender_2023').make_can_msg(MESSAGE, SOURCE, values)[1])
  words = (msg.size - 5) // 2
  h = poly(((((flags & 3) << 18) | (msg.address << 7) | words) << 11) ^ (0x1a << 20), 11, 0x385)
  header = bytes([(flags << 3) | (msg.address >> 8), msg.address & 255,
                  (words << 1) | (h >> 10), (h >> 2) & 255, ((h & 3) << 6) | cycle])
  source = header + data[2:-3]
  crc = poly((int.from_bytes(source, 'big') << 24) ^ (0xfedcba << (len(source) * 8)), 24, 0x5d6dcb)
  data[-3:] = crc.to_bytes(3, 'big')
  return bytes(data)


def test_runtime_dbc_layout_and_independent_crc():
  d = DBC('landrover_defender_2023').name_to_msg[MESSAGE]
  assert d.address == 0x31 and d.size == 31
  s = d.sigs['DRIVER_HANDLE_WARNING_REQUEST_RAW']
  assert (s.start_bit, s.size, s.is_little_endian) == (70, 1, False)
  w = OemSteeringWarning()
  w.reset(1)
  body = frame()
  assert body[8] & 64 and body[1] % 8 == 1
  assert w.receive(d.address, SOURCE, body, 10)
  assert w.snapshot(10)['valid'] and w.snapshot(10)['requested']


def test_c1_clear_and_c2_state_are_separate():
  w = OemSteeringWarning()
  assert w.receive(w.address, SOURCE, frame(), 10)
  assert w.receive(w.address, SOURCE, frame(2, False, c2=(True, True, True)), 11)
  state = w.snapshot(11)
  assert state['requested'] and state['valid'] and state['c2M94'] and state['c2M95'] and state['c2M97']
  assert w.receive(w.address, SOURCE, frame(9, False), 12)
  state = w.snapshot(12)
  assert state['valid'] and not state['requested'] and state['c2Valid']


def test_m96_is_a_versioned_raw_observation_not_a_c1_warning_request():
  w = OemSteeringWarning()
  initial = w.snapshot(10)
  assert initial['version'] == 1 and initial['c2RawVersion'] == 1
  assert not initial['c2Valid'] and not initial['c2M96']
  assert w.receive(w.address, SOURCE, frame(requested=False), 10)
  assert w.receive(w.address, SOURCE, frame(2, c2=(False, True, False), c2_m96=True), 11)
  state = w.snapshot(11)
  assert state['c2Valid'] and state['c2M96'] and state['c2M95'] and not state['c2M97']
  assert state['valid'] and not state['requested'] and state['observedMonoTime'] == 10
  assert w.receive(w.address, SOURCE, frame(10, c2_m96=False), 12)
  state = w.snapshot(12)
  assert state['c2Valid'] and not state['c2M96'] and state['c2RawVersion'] == 1
  assert not state['requested']


def test_m96_duplicate_conflict_wrap_expiry_and_restart_preserve_c1():
  w = OemSteeringWarning()
  assert w.receive(w.address, SOURCE, frame(), 100)
  assert w.receive(w.address, SOURCE, frame(58, c2_m96=True), 101)
  assert not w.receive(w.address, SOURCE, frame(58, c2_m96=True), 110)
  assert w.snapshot(110)['c2ObservedMonoTime'] == 101
  assert not w.receive(w.address, SOURCE, frame(58, c2_m96=False), 120)
  assert not w.snapshot(120)['c2Valid'] and w.snapshot(120)['requested']
  assert w.receive(w.address, SOURCE, frame(2, c2_m96=True), 130)
  assert not w.snapshot(130 + TIMEOUT_NS)['c2Valid']
  w.reset(130 + TIMEOUT_NS)
  state = w.snapshot(131 + TIMEOUT_NS)
  assert state['c2RawVersion'] == 1 and not state['c2Valid'] and not state['c2M96']
  assert not w.receive(w.address, SOURCE, frame(10, c2_m96=True), 129 + TIMEOUT_NS)


def test_old_dbc_without_m96_keeps_old_observations_and_marks_m96_unknown(tmp_path):
  from opendbc import DBC_PATH
  from pathlib import Path
  text = (Path(DBC_PATH) / 'landrover_defender_2023.dbc').read_text()
  text = '\n'.join(line for line in text.splitlines() if 'WARNING_C2_M96_RAW' not in line)
  path = tmp_path / 'old_warning.dbc'
  path.write_text(text)
  w = OemSteeringWarning(str(path))
  assert w.receive(w.address, SOURCE, frame(), 10)
  assert w.receive(w.address, SOURCE, frame(2, c2=(True, True, True), c2_m96=True), 11)
  state = w.snapshot(11)
  assert state['valid'] and state['requested'] and state['c2Valid']
  assert state['c2M94'] and state['c2M95'] and state['c2M97']
  assert state['c2RawVersion'] == 0 and not state['c2M96']  # Unknown, not an observed zero.


def test_other_classes_wrong_bus_and_address_cannot_clear_warning():
  w = OemSteeringWarning()
  w.receive(w.address, SOURCE, frame(), 10)
  for source, address, body in [(5, w.address, frame(9, False)), (4, w.address, frame()),
                                 (SOURCE, w.address + 1, frame()), (SOURCE, w.address, frame(0, False))]:
    assert not w.receive(address, source, body, 20)
    assert w.snapshot(20)['requested'] and w.snapshot(20)['valid']


@pytest.mark.parametrize('bad,reason', [('length', 'BAD_LENGTH'), ('crc', 'BAD_CRC'),
                                      ('metadata', 'BAD_METADATA'), ('null', 'NULL_FRAME'), ('event', 'INVALID_EVENT')])
def test_bad_input_invalidates_observation_not_vehicle_state(bad, reason):
  w = OemSteeringWarning()
  w.receive(w.address, SOURCE, frame(), 10)
  body = bytearray(frame(9))
  if bad == 'length':
    body.pop()
  elif bad == 'crc':
    body[10] ^= 1
  elif bad == 'metadata':
    body[0] = 32
  elif bad == 'null':
    body = frame(9, flags=0)
  assert not w.receive(w.address, SOURCE, body, 20, valid=bad != 'event')
  state = w.snapshot(20)
  assert not state['valid'] and state['reason'] == reason


def test_expiry_duplicate_conflict_and_recovery():
  w = OemSteeringWarning()
  w.receive(w.address, SOURCE, frame(), 10)
  assert not w.receive(w.address, SOURCE, frame(), 100)
  assert w.snapshot(100)['observedMonoTime'] == 10
  assert not w.snapshot(10 + TIMEOUT_NS)['valid']
  assert w.receive(w.address, SOURCE, frame(), 10 + TIMEOUT_NS)
  assert not w.receive(w.address, SOURCE, frame(1, False), 11 + TIMEOUT_NS)
  assert w.snapshot(11 + TIMEOUT_NS)['reason'] == 'CONFLICTING_CYCLE'
  assert w.receive(w.address, SOURCE, frame(9, False), 12 + TIMEOUT_NS)
  assert not w.snapshot(12 + TIMEOUT_NS)['requested']


def test_cycle_wrap_and_same_batch_order_with_capture_reset():
  w = OemSteeringWarning()
  w.reset(100)
  assert not w.receive(w.address, SOURCE, frame(), 99)
  assert w.receive(w.address, SOURCE, frame(57, False), 100)
  assert w.receive(w.address, SOURCE, frame(1), 100)
  assert w.snapshot(100)['requested']
  assert not w.receive(w.address, SOURCE, frame(9, False), 99)
  w.reset(200)
  assert not w.snapshot(200)['valid'] and w.snapshot(200)['sourceEpoch'] == 200


def test_warning_message_does_not_register_in_vehicle_can_parser():
  from opendbc.can.parser import CANParser
  p = CANParser('landrover_defender_2023', [('CRUISE_HUD_FLEXRAY_TO_OP', 20)], 1)
  assert w_address() not in p.addresses


def w_address():
  return DBC('landrover_defender_2023').name_to_msg[MESSAGE].address


def test_non_warning_changes_in_same_cycle_do_not_invalidate_or_refresh_warning():
  w = OemSteeringWarning()
  w.receive(w.address, SOURCE, frame(), 100)
  assert not w.receive(w.address, SOURCE, frame(1, True, c2=(True, True, True)), 110)
  state = w.snapshot(110)
  assert state['valid'] and state['requested'] and state['observedMonoTime'] == 100
  assert not w.receive(w.address, SOURCE, b'', 99)
  assert w.snapshot(110)['valid']
