import math
from dataclasses import FrozenInstanceError

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.defender_longitudinal_can import DefenderLongitudinalPacker, RequestKind
from opendbc.car.landrover.defender_longitudinal_pending import DefenderLongitudinalPending
from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, MESSAGE, FixtureFrame, RequestCodec


# Small synthetic nanosecond values exercise boundaries, not an operational TTL.
def pending():
  return DefenderLongitudinalPending(max_origin_age_ns=100)


def test_only_latest_target_is_taken_once_without_restamping_or_sequence_bursts():
  value = pending()
  assert value.take(now_ns=0) is None
  for now in range(40):
    assert value.offer(now / 10, generated_ns=now, now_ns=now)
  request = value.take(now_ns=50)
  assert (request.kind, request.acceleration_mps2, request.generated_ns) == (RequestKind.ACTIVE, 3.9, 39)
  assert value.take(now_ns=50) is None
  with pytest.raises(FrozenInstanceError):
    request.generated_ns = 50


def test_same_value_with_new_origin_is_a_new_update_but_duplicate_does_not_refresh_age():
  value = pending()
  assert value.offer(1, generated_ns=0, now_ns=0)
  assert value.take(now_ns=1).generated_ns == 0
  assert not value.offer(1, generated_ns=0, now_ns=2)
  assert not value.offer(2, generated_ns=0, now_ns=3)
  assert value.offer(1, generated_ns=4, now_ns=4)
  assert not value.offer(9, generated_ns=3, now_ns=5)
  request = value.take(now_ns=6)
  assert (request.acceleration_mps2, request.generated_ns) == (1, 4)


@pytest.mark.parametrize('age', [99, 100, 101])
def test_expiration_uses_origin_and_strict_boundary_at_offer_and_take(age):
  value = pending()
  assert value.offer(1, generated_ns=10, now_ns=10)
  request = value.take(now_ns=10 + age)
  assert (request is not None) == (age < 100)
  delayed = pending()
  assert delayed.offer(1, generated_ns=10, now_ns=10 + age) == (age < 100)
  if age >= 100:
    assert value.last_reason == delayed.last_reason == 'ORIGIN_EXPIRED'
    assert not value.offer(1, generated_ns=200, now_ns=200)


@pytest.mark.parametrize('cancel_time', [10, 11])
def test_cancel_replaces_pending_active_and_cannot_be_overwritten_or_reopened(cancel_time):
  value = pending()
  assert value.offer(2, generated_ns=10, now_ns=10)
  assert value.cancel(generated_ns=cancel_time, now_ns=11)
  assert not value.offer(3, generated_ns=12, now_ns=12)
  assert not value.cancel(generated_ns=13, now_ns=13)
  request = value.take(now_ns=14)
  assert (request.kind, request.acceleration_mps2, request.generated_ns) == (RequestKind.CANCEL, 0, cancel_time)
  assert value.take(now_ns=15) is None
  assert not value.offer(3, generated_ns=16, now_ns=16)


def test_old_cancel_cannot_replace_newer_source_and_cancel_expiry_is_not_renewed():
  value = pending()
  assert value.offer(2, generated_ns=10, now_ns=10)
  assert not value.cancel(generated_ns=9, now_ns=11)
  assert value.cancel(generated_ns=10, now_ns=12)
  assert not value.cancel(generated_ns=50, now_ns=50)
  assert value.take(now_ns=110) is None
  assert value.last_reason == 'ORIGIN_EXPIRED'


@pytest.mark.parametrize('invalid', [True, None, '1', math.nan, math.inf, -math.inf, 10**1000])
def test_invalid_new_target_discards_pending_and_cannot_resume(invalid):
  value = pending()
  assert value.offer(1, generated_ns=1, now_ns=1)
  assert not value.offer(invalid, generated_ns=2, now_ns=2)
  assert value.take(now_ns=3) is None
  assert value.last_reason == 'INVALID_TARGET'
  assert not value.offer(1, generated_ns=4, now_ns=4)


@pytest.mark.parametrize('invalid', [True, None, -1, 1.5, 11])
def test_invalid_or_future_origin_drops_previous_target(invalid):
  value = pending()
  assert value.offer(1, generated_ns=1, now_ns=1)
  assert not value.offer(2, generated_ns=invalid, now_ns=10)
  assert value.take(now_ns=11) is None
  assert value.last_reason == 'INVALID_OR_FUTURE_ORIGIN'


@pytest.mark.parametrize('operation', ['offer', 'cancel', 'take'])
@pytest.mark.parametrize('invalid', [True, None, -1, 1.5, 9])
def test_invalid_or_backward_local_clock_closes_without_replay(operation, invalid):
  value = pending()
  assert value.offer(1, generated_ns=10, now_ns=10)
  if operation == 'offer':
    assert not value.offer(2, generated_ns=10, now_ns=invalid)
  elif operation == 'cancel':
    assert not value.cancel(generated_ns=10, now_ns=invalid)
  else:
    assert value.take(now_ns=invalid) is None
  assert value.last_reason == 'INVALID_OR_BACKWARD_CLOCK'
  assert value.take(now_ns=11) is None


def test_partial_transport_failure_discards_local_work_without_inferring_remote_retirement():
  value = pending()
  assert value.offer(1, generated_ns=0, now_ns=0)
  submitted = value.take(now_ns=1)
  assert submitted is not None
  assert value.offer(2, generated_ns=2, now_ns=2)
  value.abort('TRANSPORT_PARTIAL_OR_FAILED')
  assert value.take(now_ns=3) is None
  assert not value.offer(2, generated_ns=4, now_ns=4)
  # The already returned record still exists. A local abort cannot undo it.
  assert submitted.acceleration_mps2 == 1


@pytest.mark.parametrize('invalid', [True, None, 0, -1, 1.5])
def test_origin_age_bound_is_explicit_and_has_no_operational_default(invalid):
  with pytest.raises(ValueError, match='max_origin_age_ns'):
    DefenderLongitudinalPending(max_origin_age_ns=invalid)
  with pytest.raises(TypeError):
    DefenderLongitudinalPending()


def test_consumed_fresh_same_value_updates_pack_as_distinct_requests_and_cancel():
  value = pending()
  formatter = DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=1)
  codec = RequestCodec()
  for sequence, generated in enumerate((0, 10, 20)):
    if sequence < 2:
      assert value.offer(1, generated_ns=generated, now_ns=generated)
    else:
      assert value.cancel(generated_ns=generated, now_ns=generated)
    request = value.take(now_ns=generated + 1)
    frame = formatter.pack(kind=request.kind, sequence=sequence + 1, activation_id=1,
                           acceleration_mps2=request.acceleration_mps2)
    decoded = codec.unpack(FixtureFrame(frame.address, frame.dat, frame.src))
    assert (decoded.sequence, decoded.acceleration_mps2) == (sequence + 1, 1 if sequence < 2 else 0)
    assert decoded.kind == request.kind
