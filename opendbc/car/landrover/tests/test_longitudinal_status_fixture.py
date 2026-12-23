"""Host-only STATUS observation tests; all gates and clocks are synthetic."""
import itertools
from dataclasses import replace

import pytest

from opendbc.can.parser import CANParser
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.tests.longitudinal_fixture import (
  FIXTURE_DBC, FIXTURE_PROFILE, PREPARE_NS, STATUS_BUDGET_NS, AssumedGates, FixtureFrame,
)
from opendbc.car.landrover.tests.longitudinal_status_fixture import (
  STATUS_MESSAGE, HostStatusFixture, ReportedState, Status, StatusCodec,
)

SID = 0x12345678
GATES = AssumedGates(True, True, True)


def status(state=ReportedState.READY, ref=0, sid=SID, profile=FIXTURE_PROFILE, selected=False, reason=0):
  return Status(state, ref, sid, profile, selected, reason)


def observer(baseline=0, sid=SID):
  value = HostStatusFixture(epoch=3, generation=7, assumed_profiles=(FIXTURE_PROFILE,))
  assert value.register_open(sid, baseline, FIXTURE_PROFILE, 0, GATES) == 'WAIT_READY'
  return value


def receive(value, report=None, now=1, **kwargs):
  frame = value.codec.pack(status() if report is None else report)
  args = {'received_ns': now, 'now_ns': now, 'epoch': 3, 'generation': 7, 'transport_bound_ns': 0}
  args.update(kwargs)
  return value.receive(frame, **args)


def poll(value, now, **kwargs):
  return value.poll(now, **{'epoch': 3, 'generation': 7, **kwargs})


@pytest.mark.parametrize('report,hex_data', [
  (status(ReportedState.UNAVAILABLE, sid=0, profile=0), '4000000000000012'),
  (status(ref=15), '5f78563412fe00b6'),
  (status(ReportedState.PERMITTED, ref=3, selected=True, reason=0x25), '6378563412fea513'),
  (status(ReportedState.INHIBITED, ref=14, reason=127), '7e78563412fe7f66'),
])
def test_independent_status_vectors_and_canparser(report, hex_data):
  codec = StatusCodec()
  frame = FixtureFrame(0x1F3, bytes.fromhex(hex_data))
  assert codec.pack(report) == frame and codec.unpack(frame) == report
  parser = CANParser(str(FIXTURE_DBC), [(STATUS_MESSAGE, 0)], 1)
  parser.update([1, [(frame.address, frame.data, frame.bus)]])
  assert parser.vl[STATUS_MESSAGE]['SESSION_SEQ_REF'] == report.sequence_ref
  assert parser.vl[STATUS_MESSAGE]['STATUS_REASON_RAW'] == report.reason_raw
  assert parser.vl[STATUS_MESSAGE]['EXTERNAL_SELECTED'] == report.selected


@pytest.mark.parametrize('profile', range(256))
def test_profile_values_are_structural_not_a_support_allowlist(profile):
  codec = StatusCodec()
  for state in ReportedState:
    report = status(state, profile=profile)
    assert codec.unpack(codec.pack(report)) == report
  # Even a well-formed profile-FE observation never creates a default session.
  value = HostStatusFixture()
  assert value.register_open(SID, 0, profile, 0, GATES) == 'UNAVAILABLE'


@pytest.mark.parametrize('reason,selected', tuple(itertools.product(range(128), (False, True))))
def test_all_reason_bits_and_selected_are_preserved_without_reason_invention(reason, selected):
  codec = StatusCodec()
  report = status(ReportedState.INHIBITED, reason=reason, selected=selected)
  assert codec.unpack(codec.pack(report)) == report


@pytest.mark.parametrize('field,value', [('state', 1), ('sequence_ref', 16), ('sequence_ref', -1),
                                        ('session_id', 1 << 32), ('session_id', True), ('profile_id', -1),
                                        ('profile_id', 256), ('selected', 1), ('reason_raw', 128)])
def test_invalid_packer_inputs_are_not_silently_masked(field, value):
  with pytest.raises(ValueError):
    StatusCodec().pack(replace(status(), **{field: value}))


def test_status_codec_uses_dbc_address_and_field_positions(tmp_path):
  text = FIXTURE_DBC.read_text().replace('BO_ 499 ', 'BO_ 500 ').replace('CM_ BO_ 499 ', 'CM_ BO_ 500 ')
  # Move profile and detail within their two bytes, preserving the fixed CRC envelope.
  text = text.replace('SUPPORTED_PROFILE_ID : 40|8', 'SUPPORTED_PROFILE_ID : 48|8')
  text = text.replace('STATUS_REASON_RAW : 48|7', 'STATUS_REASON_RAW : 40|7')
  text = text.replace('EXTERNAL_SELECTED : 55|1', 'EXTERNAL_SELECTED : 47|1')
  path = tmp_path / 'status_moved.dbc'
  path.write_text(text)
  codec = StatusCodec(path)
  report = status(ReportedState.PERMITTED, ref=13, selected=True, reason=0x25)
  frame = codec.pack(report)
  assert frame.address == 500 and frame.data[5:7] == b'\xa5\xfe'
  assert codec.unpack(frame) == report
  with pytest.raises(ValueError, match='namespace'):
    StatusCodec().unpack(frame)


@pytest.mark.parametrize('baseline,reference', tuple(itertools.product(range(16), repeat=2)))
def test_ready_requires_same_open_baseline(baseline, reference):
  value = observer(baseline)
  result = receive(value, status(ref=reference))
  assert result == ('OBSERVED_READY' if baseline == reference else 'READY_BASELINE_MISMATCH')
  assert value.ended == (baseline != reference)


@pytest.mark.parametrize('initial,state', tuple(itertools.product((None, ReportedState.READY, ReportedState.PERMITTED), ReportedState)))
def test_only_forward_reported_state_progression(initial, state):
  value = observer()
  if initial is not None:
    assert receive(value, now=1) == 'OBSERVED_READY'
  if initial == ReportedState.PERMITTED:
    assert receive(value, status(ReportedState.PERMITTED, ref=1), now=2) == 'OBSERVED_PERMITTED'
  report = status(state, ref=0 if state == ReportedState.READY else 1)
  result = receive(value, report, now=3)
  if state == ReportedState.UNAVAILABLE:
    assert result == 'REMOTE_UNAVAILABLE' and value.ended
  elif state == ReportedState.INHIBITED:
    assert result == 'REMOTE_INHIBITED' and value.ended
  elif state == ReportedState.PERMITTED and initial is None:
    assert result == 'PERMITTED_WITHOUT_READY' and value.ended
  elif state == ReportedState.READY and initial == ReportedState.PERMITTED:
    assert result == 'IGNORED_READY_REGRESSION' and value.reported_state == initial
  else:
    assert result == 'OBSERVED_' + state.name and value.reported_state == state


def test_status_does_not_create_session_local_request_or_actuator_permission():
  value = HostStatusFixture(epoch=3, generation=7, assumed_profiles=(FIXTURE_PROFILE,))
  for report in (status(), status(ReportedState.PERMITTED, selected=True)):
    assert receive(value, report) == 'NO_EXPECTED_SESSION'
    assert value.session_id is None and value.last_accepted is None
  assert not any(hasattr(value, key) for key in ('send', 'can_send', 'controls_allowed', 'active_request'))


def test_late_ready_cannot_rewind_permission_observation_or_extend_its_age():
  value = observer()
  receive(value)
  receive(value, status(ReportedState.PERMITTED, ref=1), now=2)
  previous = value.last_accepted
  assert receive(value, now=100_000_000) == 'IGNORED_READY_REGRESSION'
  assert value.last_accepted is previous and value.ignored_regressions == 1
  assert poll(value, STATUS_BUDGET_NS + 2) == 'STATUS_EXPIRED'


@pytest.mark.parametrize('cause', ['LOCAL_CANCEL', 'BRAKE', 'DRIVER_OVERRIDE', 'STATUS_TIMEOUT', 'SOURCE_FAULT'])
def test_local_termination_is_sticky_despite_later_fresh_reports(cause):
  value = observer()
  receive(value)
  assert value.terminate(cause) == cause
  for now, state in enumerate((ReportedState.PERMITTED, ReportedState.READY, ReportedState.INHIBITED), start=2):
    assert receive(value, status(state, ref=0), now=now) == 'ENDED'
    assert value.end_reason == cause and value.ended
  assert value.register_open(SID, 0, FIXTURE_PROFILE, 10, GATES) == 'SID_REUSE_OR_WRAP'
  assert value.register_open(SID + 1, 0, FIXTURE_PROFILE, 11, GATES) == 'WAIT_READY'
  assert value.reported_state is None


def test_new_session_does_not_accept_retired_session_ready_or_cancel():
  value = observer()
  receive(value)
  value.terminate('LOCAL_CANCEL')
  assert value.register_open(SID + 1, 7, FIXTURE_PROFILE, 2, GATES) == 'WAIT_READY'
  for report in (status(), status(ReportedState.INHIBITED)):
    assert receive(value, report, now=3) == 'FOREIGN_SID'
  assert value.last_accepted is None and not value.ended
  assert receive(value, status(sid=SID + 1, ref=7), now=4) == 'OBSERVED_READY'


@pytest.mark.parametrize('profile', [0, 1, 253, 255])
def test_current_sid_profile_mismatch_terminates_without_reinterpreting_payload(profile):
  value = observer()
  assert receive(value, status(profile=profile)) == 'PROFILE_MISMATCH'
  assert value.ended and value.last_accepted is None


def test_inactive_sid_zero_observation_never_reopens_current_session():
  value = observer()
  receive(value)
  assert receive(value, status(ReportedState.UNAVAILABLE, sid=0, profile=0), now=2) == 'REMOTE_UNAVAILABLE'
  assert receive(value, now=3) == 'ENDED'


@pytest.mark.parametrize('bad', [{'transport_bound_ns': None}, {'transport_bound_ns': -1},
                               {'transport_bound_ns': STATUS_BUDGET_NS}, {'received_ns': 2},
                               {'received_ns': -1}, {'received_ns': True}])
def test_receipt_is_not_proof_of_generation_freshness(bad):
  value = observer()
  assert receive(value, **bad) == 'STATUS_AGE_UNKNOWN_OR_EXPIRED'
  assert value.ended and value.last_accepted is None


def test_transport_and_host_processing_delay_are_counted_at_use():
  value = observer()
  assert receive(value, received_ns=1, now=90_000_000, transport_bound_ns=60_000_001) == 'STATUS_AGE_UNKNOWN_OR_EXPIRED'
  value = observer()
  assert receive(value, received_ns=1, now=90_000_000, transport_bound_ns=60_000_000) == 'OBSERVED_READY'
  assert poll(value, 90_000_001) == 'STATUS_EXPIRED'


def test_duplicate_receipt_does_not_move_generation_or_reset_prepare_deadline():
  value = observer()
  assert receive(value) == 'OBSERVED_READY'
  assert receive(value, now=STATUS_BUDGET_NS - 1, received_ns=1) == 'OBSERVED_READY'
  assert value.last_accepted.received_ns == 1
  assert poll(value, STATUS_BUDGET_NS + 1) == 'STATUS_EXPIRED'
  value = observer()
  for now in (1, 100_000_000, 200_000_000, 300_000_000, 400_000_000, PREPARE_NS - 1):
    assert receive(value, now=now) == 'OBSERVED_READY'
    assert value.register_open(SID, 0, FIXTURE_PROFILE, now, GATES) == 'SESSION_BUSY'
  assert receive(value, now=PREPARE_NS) == 'PREPARE_EXPIRED'


def test_repeated_ref_is_not_a_status_generation_counter_or_output_ack():
  value = observer()
  receive(value)
  for now, selected in enumerate((False, True, False, True), start=2):
    assert receive(value, status(ReportedState.PERMITTED, ref=1, selected=selected), now=now) == 'OBSERVED_PERMITTED'
  assert value.selected_order_ambiguous and value.last_observed.status.selected
  assert value.last_accepted.status.sequence_ref == 1
  assert not hasattr(value, 'selected_confirmed')


@pytest.mark.parametrize('change', [{'epoch': 4}, {'generation': 8}, {'now_ns': 0}])
def test_clock_reset_generation_loss_does_not_recover_from_one_status(change):
  value = observer()
  receive(value)
  assert value.poll(**{'now_ns': 2, 'epoch': 3, 'generation': 7, **change}) == 'CLOCK_OR_GENERATION'
  assert receive(value, now=3) == 'ENDED'
  value.lose_context(epoch=4, generation=8, now_ns=0)
  assert value.register_open(SID + 1, 0, FIXTURE_PROFILE, 1) == 'UNAVAILABLE'


def test_fifo_receipt_reordering_and_sid_wrap_are_not_auto_repaired():
  value = observer()
  receive(value, now=2)
  assert receive(value, received_ns=1, now=3) == 'REORDERED_RECEIPT'
  assert value.ended
  value = observer(sid=0xFFFFFFFF)
  value.terminate('CANCEL')
  assert value.register_open(0, 0, FIXTURE_PROFILE, 1, GATES) == 'SID_REUSE_OR_WRAP'
  with pytest.raises(ValueError):
    value.register_open(1 << 32, 0, FIXTURE_PROFILE, 1, GATES)


@pytest.mark.parametrize('change', [{'bus': 0}, {'bus': 2}, {'address': 0x1FA}, {'address': 0x1FB}])
def test_foreign_can_namespace_is_not_used_as_capability_or_session_state(change):
  value = observer()
  frame = replace(value.codec.pack(status()), **change)
  assert value.receive(frame, received_ns=1, now_ns=1, epoch=3, generation=7,
                       transport_bound_ns=0) == 'FOREIGN_NAMESPACE'
  assert not value.ended and value.last_accepted is None


@pytest.mark.parametrize('change', [{'extended': True}, {'rtr': True}, {'data': b''},
                                   {'data': b'\0' * 7}, {'data': b'\0' * 9}])
def test_recognized_id_with_wrong_frame_shape_is_not_a_valid_observation(change):
  value = observer()
  frame = replace(value.codec.pack(status()), **change)
  assert value.receive(frame, received_ns=1, now_ns=1, epoch=3, generation=7,
                       transport_bound_ns=0) == 'INVALID_ENVELOPE'
  assert value.ended and value.last_accepted is None


def test_observation_storage_is_fixed_and_counters_saturate():
  value = observer()
  value.foreign_frames = value.ignored_regressions = 0xFFFFFFFF
  frame = replace(value.codec.pack(status()), bus=0)
  value.receive(frame, received_ns=1, now_ns=1, epoch=3, generation=7, transport_bound_ns=0)
  assert value.foreign_frames == 0xFFFFFFFF
  receive(value, now=2)
  receive(value, status(ReportedState.PERMITTED, ref=1), now=3)
  for now in range(4, 100):
    assert receive(value, now=now) == 'IGNORED_READY_REGRESSION'
  assert value.ignored_regressions == 0xFFFFFFFF
  assert not any(isinstance(item, (list, dict, set)) for item in vars(value).values())


@pytest.mark.parametrize('bit', range(64))
def test_recognized_corrupted_status_terminates_current_expectation(bit):
  value = observer()
  frame = value.codec.pack(status())
  data = bytearray(frame.data)
  data[bit // 8] ^= 1 << (bit % 8)
  frame = replace(frame, data=bytes(data))
  assert value.receive(frame, received_ns=1, now_ns=1, epoch=3, generation=7,
                       transport_bound_ns=0) == 'INVALID_ENVELOPE'
  assert value.ended


@pytest.mark.parametrize('version', [0, 2, 3])
def test_unsupported_version_with_valid_crc_is_not_a_support_fallback(version):
  value = observer()
  fields = {'PROTOCOL_VERSION': version, 'STATUS_STATE': 1, 'SESSION_SEQ_REF': 0,
            'SESSION_ID': SID, 'SUPPORTED_PROFILE_ID': FIXTURE_PROFILE, 'FRAME_CRC': 0}
  address, data, bus = value.codec.packer.make_can_msg(STATUS_MESSAGE, 1, fields)
  fields['FRAME_CRC'] = defender_crc(data[:7])
  address, data, bus = value.codec.packer.make_can_msg(STATUS_MESSAGE, bus, fields)
  assert value.receive(FixtureFrame(address, data, bus), received_ns=1, now_ns=1, epoch=3, generation=7,
                       transport_bound_ns=0) == 'INVALID_ENVELOPE'
