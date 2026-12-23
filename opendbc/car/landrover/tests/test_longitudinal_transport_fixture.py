from dataclasses import replace
import itertools

import pytest

from opendbc.car.landrover.tests.longitudinal_fixture import (
  REQUEST_BUDGET_NS, Kind, Request, RequestCodec, TransitBudget, source_origin,
)
from opendbc.car.landrover.tests.longitudinal_transport_fixture import (
  QueuedRequest, RetireScope, RetirementFixture, TimedStage, UsbWriteFixture,
)

SID = 0x12345678


def entry(sequence=0, born=0):
  request = Request(Kind.ACTIVE, sequence, SID, 1)
  origin = source_origin(request, domain='host', epoch=1, generated_ns=born)
  return QueuedRequest(RequestCodec().pack(request), TransitBudget(REQUEST_BUDGET_NS, 'host', 1, born, 7, origin))


def stage(domain='host', epoch=1, *, capacity=2, metadata=True, generation=7):
  return TimedStage(capacity=capacity, domain=domain, epoch=epoch, generation=generation,
                    session_id=SID, assumed_metadata=metadata)


def test_default_legacy_path_has_no_synthetic_metadata_support():
  current = TimedStage(capacity=2, domain='host', epoch=1, generation=7, session_id=SID)
  assert current.admit(entry(), 0) == 'REJECTED_PROVENANCE_OR_AGE'
  assert len(current.items) == 0


def test_hops_keep_frame_and_original_generation_not_republish_time():
  host, mcu, mailbox = stage(), stage('mcu', 10), stage('mcu', 10)
  record = entry()
  assert host.admit(record, 10_000_000) == 'QUEUED_FIXTURE'
  assert host.move_to(mcu, now_ns=20_000_000, transfer_bound_ns=5_000_000,
                       destination_entry_ns=9_000_000_000) == 'QUEUED_FIXTURE'
  assert mcu.items[0].budget.remaining_ns == 75_000_000
  assert mcu.move_to(mailbox, now_ns=9_030_000_000, transfer_bound_ns=1_000_000,
                      destination_entry_ns=9_030_000_000) == 'QUEUED_FIXTURE'
  result = mailbox.take(9_040_000_000)
  assert result.budget.remaining_ns == 34_000_000
  assert result.budget.origin is record.budget.origin and result.frame is record.frame
  assert result.budget.origin.generated_ns == 0


@pytest.mark.parametrize('age', [REQUEST_BUDGET_NS, REQUEST_BUDGET_NS + 1])
def test_stale_republish_cannot_refresh_request(age):
  host = stage()
  assert host.admit(entry(), age) == 'REJECTED_PROVENANCE_OR_AGE'
  assert not host.items


def test_full_destination_does_not_renew_age_or_transfer_ownership():
  host, mcu = stage(), stage(capacity=1)
  assert host.admit(entry(), 0) == mcu.admit(entry(1), 0) == 'QUEUED_FIXTURE'
  assert host.move_to(mcu, now_ns=90_000_000, transfer_bound_ns=0, destination_entry_ns=90_000_000) == 'DESTINATION_FULL'
  assert len(host.items) == len(mcu.items) == 1
  mcu.take(90_000_000)
  assert host.move_to(mcu, now_ns=REQUEST_BUDGET_NS, transfer_bound_ns=0,
                       destination_entry_ns=REQUEST_BUDGET_NS) == 'EXPIRED_OR_INVALID_CONTEXT'
  assert not host.items and not mcu.items


@pytest.mark.parametrize('unknown', [None, REQUEST_BUDGET_NS, REQUEST_BUDGET_NS + 1])
def test_unknown_or_consumed_link_budget_cannot_admit_next_hop(unknown):
  host, mcu = stage(), stage('mcu', 10)
  host.admit(entry(), 0)
  assert host.move_to(mcu, now_ns=0, transfer_bound_ns=unknown, destination_entry_ns=1) == 'UNKNOWN_OR_EXPIRED_HANDOFF'
  assert not mcu.items and not host.items


@pytest.mark.parametrize('mode', ['metadata_lost', 'generation_changed', 'session_changed', 'clock_epoch_changed'])
def test_destination_independently_checks_context(mode):
  host, mcu = stage(), stage('mcu', 10)
  record = entry()
  if mode == 'metadata_lost':
    mcu.assumed_metadata = False
  elif mode == 'generation_changed':
    mcu.generation = 8
  elif mode == 'session_changed':
    mcu.session_id = SID + 1
  else:
    record = replace(record, budget=replace(record.budget, epoch=2))
  if mode == 'clock_epoch_changed':
    assert host.admit(record, 0) == 'REJECTED_PROVENANCE_OR_AGE'
  else:
    assert host.admit(record, 0) == 'QUEUED_FIXTURE'
    assert host.move_to(mcu, now_ns=1, transfer_bound_ns=1, destination_entry_ns=1) == 'REJECTED_PROVENANCE_OR_AGE'
  assert not mcu.items


def test_cancel_closes_local_stage_but_does_not_imply_other_stages_retired():
  host, mcu = stage(), stage('mcu', 10)
  host.admit(entry(), 0)
  host.move_to(mcu, now_ns=1, transfer_bound_ns=1, destination_entry_ns=1)
  assert host.cancel() == 0 and len(mcu.items) == 1
  assert host.admit(entry(1), 2) == 'REJECTED_PROVENANCE_OR_AGE'
  assert mcu.cancel() == 1 and mcu.take(3) is None
  assert not RetirementFixture(SID, 7).assumed_complete


def test_queue_capacity_and_back_to_back_expiration_are_bounded():
  value = stage(capacity=1)
  assert value.admit(entry(), 0) == 'QUEUED_FIXTURE'
  assert value.admit(entry(1), 1) == 'FULL'
  assert value.take(REQUEST_BUDGET_NS) is None and value.drops == 1
  assert value.overflows == 1 and not value.items


@pytest.mark.parametrize('mode', ['wrong_sequence', 'wrong_sid', 'invalid_crc', 'inflated_budget', 'cancel_as_active'])
def test_metadata_cannot_be_attached_to_an_unrelated_packet_or_renew_budget(mode):
  value = stage()
  record = entry()
  if mode in ('wrong_sequence', 'wrong_sid', 'cancel_as_active'):
    request = Request(Kind.CANCEL if mode == 'cancel_as_active' else Kind.ACTIVE,
                      1 if mode == 'wrong_sequence' else 0,
                      SID + 1 if mode == 'wrong_sid' else SID, 0)
    record = replace(record, frame=RequestCodec().pack(request))
  elif mode == 'inflated_budget':
    record = replace(record, budget=replace(record.budget, remaining_ns=REQUEST_BUDGET_NS + 1))
  else:
    record = replace(record, frame=replace(record.frame, data=bytes(8)))
  assert value.admit(record, 0) == 'REJECTED_PROVENANCE_OR_AGE'
  assert not value.items


@pytest.mark.parametrize('transferred,ok', tuple(itertools.product(range(29), (False, True))))
def test_partial_bulk_result_tracks_possible_prefix_not_ack_or_rollback(transferred, ok):
  value = UsbWriteFixture((14, 14))  # Current Classic CAN USB record sizes, not a proposed metadata encoding.
  result = value.finish(transferred, result_ok=ok)
  assert result.possibly_complete_packets == transferred // 14
  assert result.partial_packet_bytes == transferred % 14
  assert result.tainted == (not ok or transferred != 28)
  with pytest.raises(ValueError, match='no_replay'):
    value.finish(transferred, result_ok=True)
  assert not RetirementFixture(SID, 7).assumed_complete


def test_usb_lengths_are_explicit_bounded_and_never_encoded_or_sent():
  for lengths in ((), (0,), (4097,), tuple(1 for _ in range(33))):
    with pytest.raises(ValueError):
      UsbWriteFixture(lengths)
  with pytest.raises(ValueError):
    UsbWriteFixture((14,)).finish(15, result_ok=True)


@pytest.mark.parametrize('missing', list(RetireScope))
def test_no_single_owner_ack_is_end_to_end_retirement(missing):
  value = RetirementFixture(SID, 7, {scope: i for i, scope in enumerate(RetireScope)})
  for i, scope in enumerate(RetireScope):
    if scope != missing:
      assert value.acknowledge_fixture(scope, session_id=SID, generation=7, owner_epoch=i,
                                       no_old_commit=True, selected_ended=True)
  assert not value.assumed_complete


@pytest.mark.parametrize('change', [{'session_id': SID + 1}, {'generation': 8}, {'owner_epoch': None},
                                   {'owner_epoch': 2}, {'no_old_commit': None}, {'no_old_commit': False}])
def test_ack_requires_matching_scope_context_and_explicit_evidence(change):
  value = RetirementFixture(SID, 7, {RetireScope.HOST_QUEUE: 1})
  args = {'session_id': SID, 'generation': 7, 'owner_epoch': 1, 'no_old_commit': True, **change}
  assert not value.acknowledge_fixture(RetireScope.HOST_QUEUE, **args)
  assert not value.assumed_complete


def test_reset_or_unknown_owner_is_not_repaired_by_old_ack_replay():
  epochs = {scope: i for i, scope in enumerate(RetireScope)}
  value = RetirementFixture(SID, 7, epochs)
  for scope, epoch in epochs.items():
    value.acknowledge_fixture(scope, session_id=SID, generation=7, owner_epoch=epoch,
                              no_old_commit=True, selected_ended=True)
  assert value.assumed_complete  # Only the conjunction of supplied synthetic claims.
  value.invalidate_context()
  for scope, epoch in epochs.items():
    assert not value.acknowledge_fixture(scope, session_id=SID, generation=7, owner_epoch=epoch, no_old_commit=True)
  assert not value.assumed_complete
  assert not RetirementFixture(SID, 7).acknowledge_fixture(RetireScope.HOST_QUEUE, session_id=SID,
                                                          generation=7, owner_epoch=0, no_old_commit=True)


@pytest.mark.parametrize('change', [{'session_id': True}, {'generation': True}, {'owner_epoch': False}])
def test_boolean_values_cannot_impersonate_integer_ack_identity(change):
  value = RetirementFixture(1, 1, {RetireScope.HOST_QUEUE: 0})
  args = {'session_id': 1, 'generation': 1, 'owner_epoch': 0, 'no_old_commit': True, **change}
  assert not value.acknowledge_fixture(RetireScope.HOST_QUEUE, **args)


@pytest.mark.parametrize('selected', [None, False])
def test_cancel_commit_ack_is_not_remote_output_retirement(selected):
  scope = RetireScope.REMOTE_OUTPUT
  value = RetirementFixture(SID, 7, {scope: 1})
  assert not value.acknowledge_fixture(scope, session_id=SID, generation=7, owner_epoch=1,
                                      no_old_commit=True, selected_ended=selected)


def test_selected_ended_alone_is_not_proof_that_old_requests_cannot_commit():
  value = RetirementFixture(SID, 7, {RetireScope.REMOTE_OUTPUT: 1})
  assert not value.acknowledge_fixture(RetireScope.REMOTE_OUTPUT, session_id=SID, generation=7,
                                      owner_epoch=1, no_old_commit=None, selected_ended=True)
