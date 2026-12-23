"""Independent draft vectors and assumed-time scenarios; no hardware or sender."""
import ast
import itertools
import math
from dataclasses import replace
from pathlib import Path

import pytest

from opendbc import DBC_PATH
from opendbc.can.parser import CANParser
from opendbc.car.landrover.tests.longitudinal_fixture import (
  FIXTURE_DBC, FIXTURE_PROFILE, LEASE_NS, MESSAGE, MIN_GENERATION_NS, OPERATIONAL_PROFILES, PREPARE_NS,
  REQUEST_BUDGET_NS, STATUS_BUDGET_NS, AssumedGates, DestinationFixture, FixtureFrame,
  Kind, Request, RequestCodec, TransitBudget, source_origin, status_age_upper,
)

SID = 0x12345678
ASSUMPTIONS = AssumedGates(True, True, True)


@pytest.fixture
def codec():
  return RequestCodec()


def active(sequence=1, acceleration=1.0, session_id=SID):
  return Request(Kind.ACTIVE, sequence, session_id, acceleration)


def destination(baseline=0, gates=ASSUMPTIONS):
  return DestinationFixture(SID, baseline, 0, 3, 4, gates)


def receive(target, requests, now=1, **kwargs):
  options = {'epoch': 3, 'generation': 4, 'admission_age_ns': 0, 'driver_after_ready': True}
  options.update(kwargs)
  return target.receive_batch(tuple(requests), now, **options)


@pytest.mark.parametrize('kind,value,hex_data', [
  (Kind.ACTIVE, -1.0, '50 78 56 34 12 18 fc ea'),
  (Kind.ACTIVE, 0.0, '50 78 56 34 12 00 00 e7'),
  (Kind.ACTIVE, 1.0, '50 78 56 34 12 e8 03 cc'),
  (Kind.CANCEL, 0.0, '60 78 56 34 12 00 00 31'),
])
def test_published_independent_vectors(codec, kind, value, hex_data):
  request = Request(kind, 0, SID, value)
  wire = bytes.fromhex(hex_data)
  frame = codec.pack(request)
  assert (frame.address, frame.bus, frame.data) == (0x1F1, 1, wire)
  assert codec.unpack(FixtureFrame(0x1F1, wire)) == request
  parser = CANParser(str(FIXTURE_DBC), [(MESSAGE, 0)], 1)
  parser.update([1, [(frame.address, frame.data, frame.bus)]])
  assert parser.vl[MESSAGE]['ACCEL_REQUEST_MPS2'] == value
  assert parser.vl[MESSAGE]['SESSION_ID'] == SID


@pytest.mark.parametrize('sequence,session_id', tuple(itertools.product(range(16), [1, SID, 0xFFFFFFFF])))
def test_dbc_pack_unpack_ids_and_sequence(codec, sequence, session_id):
  for raw in (-32768, -12345, -1, 0, 1, 12345, 32767):
    request = active(sequence, raw * 0.001, session_id)
    assert codec.unpack(codec.pack(request)) == request


@pytest.mark.parametrize('value,raw', [(0.0005, 1), (-0.0005, 0), (0.0015, 2), (-0.0015, -1)])
def test_packer_rounding_contract(codec, value, raw):
  assert codec.unpack(codec.pack(active(acceleration=value))).acceleration_mps2 == raw * 0.001


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf, True, '1', None, -32.769, 32.768,
                                 math.nextafter(-32.768, -math.inf), math.nextafter(32.767, math.inf)])
def test_finite_and_representation_checks_precede_packer(codec, value):
  with pytest.raises(ValueError):
    codec.pack(active(acceleration=value))


@pytest.mark.parametrize('field,value', [('sequence', -1), ('sequence', 16), ('sequence', True),
                                        ('sequence', 1.5), ('session_id', 0), ('session_id', -1),
                                        ('session_id', 1 << 32), ('session_id', True), ('kind', 1)])
def test_no_silent_integer_masking(codec, field, value):
  with pytest.raises(ValueError):
    codec.pack(replace(active(), **{field: value}))


@pytest.mark.parametrize('kind', [Kind.INACTIVE, Kind.CANCEL])
def test_inactive_zero_is_not_an_active_zero_request(codec, kind):
  frame = codec.pack(Request(kind, 0, SID, 0.0))
  assert frame.data != codec.pack(active(0, 0.0)).data
  with pytest.raises(ValueError, match='inactive_value'):
    codec.pack(Request(kind, 0, SID, 0.001))


@pytest.mark.parametrize('bit', range(64))
def test_every_single_bit_corruption_rejected(codec, bit):
  frame = codec.pack(active())
  data = bytearray(frame.data)
  data[bit // 8] ^= 1 << (bit % 8)
  with pytest.raises(ValueError, match='crc'):
    codec.unpack(replace(frame, data=bytes(data)))


@pytest.mark.parametrize('change', [{'bus': 0}, {'bus': 2}, {'address': 0x1F2}, {'address': 0x1F3},
                                   {'extended': True}, {'rtr': True}, {'data': b'\0' * 7}, {'data': b'\0' * 9}])
def test_wrong_namespace_and_length_rejected(codec, change):
  with pytest.raises(ValueError):
    codec.unpack(replace(codec.pack(active()), **change))


@pytest.mark.parametrize('fields', [{'PROTOCOL_VERSION': 0}, {'PROTOCOL_VERSION': 2}, {'PROTOCOL_VERSION': 3},
                                   {'REQUEST_KIND': 3}, {'SESSION_ID': 0},
                                   {'REQUEST_KIND': 0, 'ACCEL_REQUEST_MPS2': 1},
                                   {'REQUEST_KIND': 2, 'ACCEL_REQUEST_MPS2': -1}])
def test_valid_crc_does_not_authorize_bad_fields(codec, fields):
  from opendbc.car.landrover.landrovercan import defender_crc
  values = {'PROTOCOL_VERSION': 1, 'REQUEST_KIND': 1, 'REQUEST_SEQ': 0,
            'SESSION_ID': SID, 'ACCEL_REQUEST_MPS2': 0, 'FRAME_CRC': 0, **fields}
  address, data, bus = codec.packer.make_can_msg(MESSAGE, 1, values)
  values['FRAME_CRC'] = defender_crc(data[:7])
  address, data, bus = codec.packer.make_can_msg(MESSAGE, bus, values)
  with pytest.raises(ValueError):
    codec.unpack(FixtureFrame(address, data, bus))


def test_codec_follows_dbc_address_and_signal_position(codec, tmp_path):
  original = FIXTURE_DBC.read_text()
  # Keep the relocation test independent of the SESSION fixture at ID 498.
  source = original.replace('BO_ 497 ', 'BO_ 1194 ').replace('CM_ BO_ 497 ', 'CM_ BO_ 1194 ')
  source = source.replace('PROTOCOL_VERSION : 6|2', 'PROTOCOL_VERSION : 4|2')
  source = source.replace('REQUEST_KIND : 4|2', 'REQUEST_KIND : 6|2')
  moved = tmp_path / 'draft_moved.dbc'
  moved.write_text(source)
  other = RequestCodec(moved)
  request = Request(Kind.CANCEL, 7, SID, 0.0)
  frame = other.pack(request)
  assert frame.address == 1194 and frame.data[0] == 0x97
  assert other.unpack(frame) == request
  with pytest.raises(ValueError, match='namespace'):
    codec.unpack(frame)


def budget():
  origin = source_origin(active(), domain='host', epoch=3, generated_ns=10_000)
  return TransitBudget(REQUEST_BUDGET_NS, 'host', 3, 10_000, 4, origin)


def handoff(value, **kwargs):
  args = {'now_ns': 20_000, 'domain': 'host', 'epoch': 3, 'generation': 4,
          'transfer_bound_ns': 5_000, 'next_domain': 'panda', 'next_epoch': 8, 'next_entry_ns': 1}
  args.update(kwargs)
  return value.handoff(**args)


def test_independent_clocks_subtract_only_local_elapsed_and_explicit_handoff_bound():
  first = handoff(budget())
  assert first.remaining_ns == REQUEST_BUDGET_NS - 15_000
  second = handoff(first, now_ns=10_001, domain='panda', epoch=8, next_domain='fpga',
                   next_epoch=10, next_entry_ns=9_000_000_000)
  assert second.remaining_ns == REQUEST_BUDGET_NS - 30_000
  assert second.entered_ns == 9_000_000_000  # Unrelated absolute clocks are never subtracted.
  assert second.generation == 4
  assert second.origin is first.origin and second.origin.session_id == SID
  assert second.origin.generated_ns == 10_000


@pytest.mark.parametrize('gap', [MIN_GENERATION_NS - 1, MIN_GENERATION_NS, 10 * MIN_GENERATION_NS])
def test_generation_minimum_is_not_a_receive_interval_or_catchup_permission(gap):
  previous = source_origin(active(15), domain='host', epoch=3, generated_ns=1)
  if gap < MIN_GENERATION_NS:
    with pytest.raises(ValueError, match='too_soon'):
      source_origin(active(0), domain='host', epoch=3, generated_ns=1 + gap, previous=previous)
  else:
    next_origin = source_origin(active(0), domain='host', epoch=3, generated_ns=1 + gap, previous=previous)
    with pytest.raises(ValueError, match='too_soon'):
      source_origin(active(1), domain='host', epoch=3, generated_ns=2 + gap, previous=next_origin)


@pytest.mark.parametrize('change', [{'domain': 'panda'}, {'epoch': 4}, {'request': active(2)},
                                   {'request': active(0, session_id=SID + 1)}])
def test_generation_reset_session_change_and_skipped_sequence_need_explicit_fixture(change):
  previous = source_origin(active(15), domain='host', epoch=3, generated_ns=1)
  args = {'request': active(0), 'domain': 'host', 'epoch': 3, 'generated_ns': MIN_GENERATION_NS + 1}
  with pytest.raises(ValueError):
    source_origin(**{**args, **change}, previous=previous)


@pytest.mark.parametrize('kind', [Kind.INACTIVE, Kind.CANCEL])
def test_active_generation_cadence_is_not_used_to_schedule_cancellation(kind):
  with pytest.raises(ValueError, match='separate_priority'):
    source_origin(Request(kind, 0, SID, 0), domain='host', epoch=3, generated_ns=1)
  target = destination()
  assert receive(target, [active()], 1) == 'FIXTURE_ACCEPTED'
  assert receive(target, [Request(kind, 0, SID, 0)], 2) == 'CANCELLED'


@pytest.mark.parametrize('change', [{'domain': 'panda'}, {'epoch': 4}, {'generation': 5}, {'now_ns': 9_999},
                                   {'transfer_bound_ns': None}, {'transfer_bound_ns': -1},
                                   {'transfer_bound_ns': True}, {'next_entry_ns': -1}])
def test_unknown_delays_reset_and_backward_clock_are_not_fresh(change):
  with pytest.raises(ValueError):
    handoff(budget(), **change)


@pytest.mark.parametrize('extra', [-1, 0, 1])
def test_budget_exact_deadline_is_expired(extra):
  kwargs = {'now_ns': 10_000 + REQUEST_BUDGET_NS + extra, 'transfer_bound_ns': 0}
  if extra < 0:
    assert handoff(budget(), **kwargs).remaining_ns == 1
  else:
    with pytest.raises(ValueError, match='expired'):
      handoff(budget(), **kwargs)


@pytest.mark.parametrize('extra', [-1, 0, 1])
def test_status_age_boundary_includes_transport_upper_bound(extra):
  args = {'now_ns': 1_000_000 + STATUS_BUDGET_NS - 100 + extra, 'received_ns': 1_000_000,
          'transport_bound_ns': 100, 'current_epoch': 3, 'received_epoch': 3}
  if extra < 0:
    assert status_age_upper(**args) == STATUS_BUDGET_NS - 1
  else:
    with pytest.raises(ValueError):
      status_age_upper(**args)


@pytest.mark.parametrize('change', [{'transport_bound_ns': None}, {'transport_bound_ns': -1},
                                   {'current_epoch': 4}, {'now_ns': 0}, {'received_ns': True}])
def test_status_receipt_alone_is_not_freshness_proof(change):
  args = {'now_ns': 100, 'received_ns': 1, 'transport_bound_ns': 0, 'current_epoch': 3, 'received_epoch': 3}
  with pytest.raises(ValueError):
    status_age_upper(**{**args, **change})


@pytest.mark.parametrize('baseline,delta', tuple(itertools.product(range(16), range(16))))
def test_sequence_wrap_duplicate_and_ambiguous_half_range(baseline, delta):
  target = destination(baseline)
  result = receive(target, [active((baseline + delta) % 16)])
  expected = 'DUPLICATE' if delta == 0 else 'FIXTURE_ACCEPTED' if delta < 8 else 'SEQUENCE_AMBIGUOUS'
  assert result == expected
  assert target.reference == ((baseline + delta) % 16 if 0 < delta < 8 else baseline)
  assert target.ended == (delta >= 8)


def test_same_value_new_sequence_renews_lease_but_duplicate_does_not():
  target = destination()
  assert receive(target, [active()], 1) == 'FIXTURE_ACCEPTED'
  assert receive(target, [active()], 50_000_001) == 'DUPLICATE'
  assert target.accepted_ns == 1
  assert receive(target, [active(2)], 100_000_001) == 'FIXTURE_ACCEPTED'
  assert target.accepted_ns == 100_000_001
  assert receive(target, [], 100_000_001 + LEASE_NS) == 'LEASE_EXPIRED'
  assert receive(target, [active(3)], 300_000_000) == 'ENDED'


@pytest.mark.parametrize('kind,sequence,order', tuple(itertools.product([Kind.INACTIVE, Kind.CANCEL], range(16), [0, 1])))
def test_cancel_priority_is_independent_of_sequence_and_same_cycle_order(kind, sequence, order):
  target = destination()
  assert receive(target, [active()]) == 'FIXTURE_ACCEPTED'
  batch = [active(2), Request(kind, sequence, SID, 0.0)]
  assert receive(target, batch[::1 if order else -1], 2) == 'CANCELLED'
  assert target.reference == 1 and target.accepted_ns == 1
  assert receive(target, [active(3)], 3) == 'ENDED'


def test_other_session_cannot_take_over_or_cancel_current_session():
  target = destination()
  assert receive(target, [active()]) == 'FIXTURE_ACCEPTED'
  assert receive(target, [active(2, session_id=SID + 1)], 2) == 'NO_CURRENT_REQUEST'
  assert receive(target, [Request(Kind.CANCEL, 0, SID + 1, 0)], 3) == 'NO_CURRENT_REQUEST'
  assert target.reference == 1 and target.accepted_ns == 1 and not target.ended


def test_multiple_active_events_need_explicit_order_and_do_not_silently_conflate():
  target = destination()
  with pytest.raises(ValueError, match='need_order'):
    receive(target, [active(1), active(2)])
  assert target.accepted_ns is None and target.reference == 0


@pytest.mark.parametrize('gates', [AssumedGates(), AssumedGates(None, True, True),
                                  AssumedGates(True, False, True), AssumedGates(True, True, False)])
def test_missing_gate_is_not_repaired_by_receipt(gates):
  target = destination(gates=gates)
  assert receive(target, [active()]) == 'UNAVAILABLE'
  target.gates = ASSUMPTIONS
  assert receive(target, [active()], 2) == 'ENDED'


@pytest.mark.parametrize('change', [{'epoch': 4}, {'generation': 5}, {'now': 0}])
def test_clock_or_generation_loss_terminates_synthetic_session(change):
  target = destination()
  assert receive(target, [active()]) == 'FIXTURE_ACCEPTED'
  assert receive(target, [active(2)], **{'now': 2, **change}) == 'CLOCK_OR_GENERATION'
  assert receive(target, [active(3)], 3) == 'ENDED'


@pytest.mark.parametrize('age', [None, -1, True, REQUEST_BUDGET_NS, REQUEST_BUDGET_NS + 1])
def test_known_request_generation_age_is_required_at_admission(age):
  target = destination()
  assert receive(target, [active()], admission_age_ns=age) == 'ADMISSION_AGE'
  assert target.accepted_ns is None and target.ended


def test_ready_requires_new_driver_event_and_does_not_extend_prepare_deadline():
  target = destination()
  assert receive(target, [active()], 1, driver_after_ready=False) == 'NEEDS_NEW_DRIVER_REQUEST'
  assert target.accepted_ns is None and target.reference == 0
  assert receive(target, [], PREPARE_NS - 1) == 'NO_CURRENT_REQUEST'
  assert receive(target, [active()], PREPARE_NS) == 'PREPARE_EXPIRED'


def test_fixture_is_not_operational_support_or_a_runtime_import():
  assert FIXTURE_PROFILE == 0xFE and OPERATIONAL_PROFILES == ()
  assert Path(DBC_PATH).resolve() not in FIXTURE_DBC.resolve().parents
  root = Path(__file__).parents[1]
  for path in root.glob('*.py'):
    tree = ast.parse(path.read_text())
    imports = [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)]
    imports += [name.name for node in ast.walk(tree) if isinstance(node, ast.Import) for name in node.names]
    assert not any(name and ('longitudinal_fixture' in name or '.tests.' in name) for name in imports), path
