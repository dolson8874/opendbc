"""Offline draft-contract oracle. No transport, OEM mapping or operational profiles.

All timing and gate inputs below are synthetic assumptions, not measured bounds
or evidence of actual retirement/reset barriers. Runtime modules must not import
this fixture. See common interfaces/defender-longitudinal-control-draft.md §9/22.
"""
import math
from dataclasses import dataclass, replace
from enum import IntEnum
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc

FIXTURE_DBC = Path(__file__).parent / 'fixtures/defender_long_v1_draft.dbc'
MESSAGE = 'DRAFT_LONG_REQUEST'
FIXTURE_BUS = 1
FIXTURE_PROFILE = 0xFE
OPERATIONAL_PROFILES: tuple[int, ...] = ()
REQUEST_BUDGET_NS = 100_000_000
MIN_GENERATION_NS = 50_000_000
LEASE_NS = 150_000_000
PREPARE_NS = 500_000_000
STATUS_BUDGET_NS = 150_000_000


class Kind(IntEnum):
  INACTIVE = 0
  ACTIVE = 1
  CANCEL = 2


def bounded_int(value: int, maximum: int, name: str) -> int:
  if type(value) is not int or not 0 <= value <= maximum:
    raise ValueError(name)
  return value


@dataclass(frozen=True)
class Request:
  kind: Kind
  sequence: int
  session_id: int
  acceleration_mps2: float


@dataclass(frozen=True)
class FixtureFrame:
  address: int
  data: bytes
  bus: int = FIXTURE_BUS
  extended: bool = False
  rtr: bool = False


class RequestCodec:
  def __init__(self, dbc_path: Path = FIXTURE_DBC):
    self.packer = CANPacker(str(dbc_path))
    self.message = DBC(str(dbc_path)).name_to_msg[MESSAGE]

  def pack(self, request: Request) -> FixtureFrame:
    if not isinstance(request.kind, Kind):
      raise ValueError('kind')
    bounded_int(request.sequence, 15, 'sequence')
    bounded_int(request.session_id, 0xFFFFFFFF, 'session_id')
    if not request.session_id:
      raise ValueError('session_id')
    value = request.acceleration_mps2
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
      raise ValueError('acceleration')
    signal = self.message.sigs['ACCEL_REQUEST_MPS2']
    minimum, maximum = -(1 << (signal.size - 1)), (1 << (signal.size - 1)) - 1
    if not minimum * signal.factor <= value <= maximum * signal.factor:
      raise ValueError('representation_range')
    raw = math.floor(value / signal.factor + 0.5)
    if not minimum <= raw <= maximum:
      raise ValueError('rounded_range')
    if request.kind != Kind.ACTIVE and value != 0:
      raise ValueError('inactive_value')
    fields = {'PROTOCOL_VERSION': 1, 'REQUEST_KIND': int(request.kind),
              'REQUEST_SEQ': request.sequence, 'SESSION_ID': request.session_id,
              'ACCEL_REQUEST_MPS2': value, 'FRAME_CRC': 0}
    address, data, bus = self.packer.make_can_msg(MESSAGE, FIXTURE_BUS, fields)
    # Fixed framing/CRC access is deliberately separate from DBC signal access.
    fields['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = self.packer.make_can_msg(MESSAGE, bus, fields)
    return FixtureFrame(address, data, bus)

  def unpack(self, frame: FixtureFrame) -> Request:
    if frame.bus != FIXTURE_BUS or frame.address != self.message.address or frame.extended or frame.rtr:
      raise ValueError('namespace')
    if len(frame.data) != self.message.size:
      raise ValueError('length')
    signals = self.message.sigs
    raw = {name: signal.get_raw_value(frame.data) for name, signal in signals.items()}
    if defender_crc(frame.data[:7]) != raw['FRAME_CRC']:
      raise ValueError('crc')
    if raw['PROTOCOL_VERSION'] != 1 or raw['REQUEST_KIND'] == 3 or not raw['SESSION_ID']:
      raise ValueError('fields')
    signal = signals['ACCEL_REQUEST_MPS2']
    signed = raw['ACCEL_REQUEST_MPS2']
    if signed & (1 << (signal.size - 1)):
      signed -= 1 << signal.size
    kind = Kind(raw['REQUEST_KIND'])
    if kind != Kind.ACTIVE and signed != 0:
      raise ValueError('inactive_value')
    return Request(kind, raw['REQUEST_SEQ'], raw['SESSION_ID'], signed * signal.factor + signal.offset)


@dataclass(frozen=True)
class Origin:
  domain: str
  epoch: int
  generated_ns: int
  session_id: int
  sequence: int


def source_origin(request: Request, *, domain: str, epoch: int, generated_ns: int,
                  previous: Origin | None = None) -> Origin:
  """Synthetic ACTIVE generation only; never throttle/delay cancellation here."""
  if request.kind is not Kind.ACTIVE:
    raise ValueError('active_origin_only_cancel_has_separate_priority')
  bounded_int(epoch, (1 << 63) - 1, 'origin_epoch')
  bounded_int(generated_ns, (1 << 63) - 1, 'generated')
  bounded_int(request.session_id, 0xFFFFFFFF, 'origin_session')
  bounded_int(request.sequence, 15, 'origin_sequence')
  if not domain or request.session_id == 0:
    raise ValueError('origin')
  if previous is not None:
    if (domain, epoch, request.session_id) != (previous.domain, previous.epoch, previous.session_id):
      raise ValueError('origin_changed_needs_new_session_fixture')
    if generated_ns - previous.generated_ns < MIN_GENERATION_NS:
      raise ValueError('generation_too_soon')
    if request.sequence != (previous.sequence + 1) % 16:
      raise ValueError('generation_sequence')
  return Origin(domain, epoch, generated_ns, request.session_id, request.sequence)


@dataclass(frozen=True)
class TransitBudget:
  """One domain's local entry time and remaining budget, never a cross-clock age."""
  remaining_ns: int
  domain: str
  epoch: int
  entered_ns: int
  generation: int
  origin: Origin

  def handoff(self, *, now_ns: int, domain: str, epoch: int, generation: int,
              transfer_bound_ns: int | None, next_domain: str, next_epoch: int, next_entry_ns: int) -> 'TransitBudget':
    for name, value in (('now', now_ns), ('epoch', epoch), ('generation', generation),
                        ('next_epoch', next_epoch), ('next_entry', next_entry_ns),
                        ('entered', self.entered_ns), ('remaining', self.remaining_ns)):
      bounded_int(value, (1 << 63) - 1, name)
    if (domain, epoch, generation) != (self.domain, self.epoch, self.generation) or now_ns < self.entered_ns:
      raise ValueError('clock_or_generation')
    if transfer_bound_ns is None:
      raise ValueError('unknown_transfer_bound')
    bounded_int(transfer_bound_ns, (1 << 63) - 1, 'transfer_bound')
    left = self.remaining_ns - (now_ns - self.entered_ns) - transfer_bound_ns
    if left <= 0:
      raise ValueError('expired')
    if not next_domain:
      raise ValueError('next_domain')
    return replace(self, remaining_ns=left, domain=next_domain, epoch=next_epoch, entered_ns=next_entry_ns)


def status_age_upper(*, now_ns: int, received_ns: int, transport_bound_ns: int | None,
                     current_epoch: int, received_epoch: int) -> int:
  bounded_int(now_ns, (1 << 63) - 1, 'now')
  bounded_int(received_ns, (1 << 63) - 1, 'received')
  bounded_int(current_epoch, (1 << 63) - 1, 'current_epoch')
  bounded_int(received_epoch, (1 << 63) - 1, 'received_epoch')
  if current_epoch != received_epoch:
    raise ValueError('status_epoch')
  if transport_bound_ns is None:
    raise ValueError('unknown_status_bound')
  bounded_int(transport_bound_ns, (1 << 63) - 1, 'status_bound')
  age = now_ns - received_ns + transport_bound_ns
  if now_ns < received_ns or age >= STATUS_BUDGET_NS:
    raise ValueError('status_expired_or_clock')
  return age


@dataclass(frozen=True)
class AssumedGates:
  """True values are test inputs only, never proof of physical conditions."""
  barrier_valid: bool = False
  profile_valid: bool = False
  retired: bool = False

  @property
  def valid(self) -> bool:
    return all(value is True for value in (self.barrier_valid, self.profile_valid, self.retired))


class DestinationFixture:
  """Small destination oracle after a synthetic OPEN, not a complete product FSM."""
  def __init__(self, session_id: int, baseline: int, opened_ns: int, epoch: int, generation: int,
               gates: AssumedGates = AssumedGates()):
    bounded_int(session_id, 0xFFFFFFFF, 'session_id')
    bounded_int(baseline, 15, 'baseline')
    for name, value in (('opened', opened_ns), ('epoch', epoch), ('generation', generation)):
      bounded_int(value, (1 << 63) - 1, name)
    if session_id == 0:
      raise ValueError('session_id')
    self.session_id, self.reference = session_id, baseline
    self.opened_ns = self.now_ns = opened_ns
    self.epoch, self.generation = epoch, generation
    self.gates = gates
    self.accepted_ns: int | None = None
    self.ended = False

  def receive_batch(self, requests: tuple[Request, ...], now_ns: int, *, epoch: int, generation: int,
                    admission_age_ns: int | None, driver_after_ready: bool = False) -> str:
    # This method consumes already validated envelopes from RequestCodec.
    if type(now_ns) is not int or now_ns < self.now_ns or (epoch, generation) != (self.epoch, self.generation):
      self.ended = True
      return 'CLOCK_OR_GENERATION'
    self.now_ns = now_ns
    if self.ended:
      return 'ENDED'
    if not self.gates.valid:
      self.ended = True
      return 'UNAVAILABLE'
    current = tuple(request for request in requests if request.session_id == self.session_id)
    if any(request.kind in (Kind.INACTIVE, Kind.CANCEL) for request in current):
      self.ended = True
      return 'CANCELLED'
    deadline = self.opened_ns + PREPARE_NS if self.accepted_ns is None else self.accepted_ns + LEASE_NS
    if now_ns >= deadline:
      self.ended = True
      return 'PREPARE_EXPIRED' if self.accepted_ns is None else 'LEASE_EXPIRED'
    if not current:
      return 'NO_CURRENT_REQUEST'
    if len(current) != 1:
      raise ValueError('multiple_active_events_need_order')
    request = current[0]
    if type(admission_age_ns) is not int or not 0 <= admission_age_ns < REQUEST_BUDGET_NS:
      self.ended = True
      return 'ADMISSION_AGE'
    delta = (request.sequence - self.reference) & 15
    if delta == 0:
      return 'DUPLICATE'
    if delta >= 8:
      self.ended = True
      return 'SEQUENCE_AMBIGUOUS'
    if self.accepted_ns is None and driver_after_ready is not True:
      return 'NEEDS_NEW_DRIVER_REQUEST'
    self.reference, self.accepted_ns = request.sequence, now_ns
    return 'FIXTURE_ACCEPTED'
