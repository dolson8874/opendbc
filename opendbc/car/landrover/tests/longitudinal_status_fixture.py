"""PC-only host observation ledger for the draft; no sender or control interface.

This is deliberately not an operational authorization FSM. Epoch/generation,
transport upper bounds and reset/profile gates are explicit synthetic inputs.
No status or scalar gate here proves that the real pipeline is retired/fresh.
"""
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.tests.longitudinal_fixture import (
  FIXTURE_BUS, FIXTURE_DBC, PREPARE_NS, AssumedGates, FixtureFrame, bounded_int, status_age_upper,
)

STATUS_MESSAGE = 'DRAFT_LONG_STATUS'


class ReportedState(IntEnum):
  UNAVAILABLE = 0
  READY = 1
  PERMITTED = 2
  INHIBITED = 3


@dataclass(frozen=True)
class Status:
  state: ReportedState
  sequence_ref: int
  session_id: int
  profile_id: int
  selected: bool = False
  reason_raw: int = 0


class StatusCodec:
  def __init__(self, dbc_path: Path = FIXTURE_DBC):
    self.packer = CANPacker(str(dbc_path))
    self.message = DBC(str(dbc_path)).name_to_msg[STATUS_MESSAGE]

  def pack(self, status: Status) -> FixtureFrame:
    if not isinstance(status.state, ReportedState) or type(status.selected) is not bool:
      raise ValueError('status_fields')
    for name, value, maximum in (('ref', status.sequence_ref, 15), ('sid', status.session_id, 0xFFFFFFFF),
                                 ('profile', status.profile_id, 255), ('reason', status.reason_raw, 127)):
      bounded_int(value, maximum, name)
    values = {'PROTOCOL_VERSION': 1, 'STATUS_STATE': int(status.state), 'SESSION_SEQ_REF': status.sequence_ref,
              'SESSION_ID': status.session_id, 'SUPPORTED_PROFILE_ID': status.profile_id,
              'EXTERNAL_SELECTED': int(status.selected), 'STATUS_REASON_RAW': status.reason_raw, 'FRAME_CRC': 0}
    address, data, bus = self.packer.make_can_msg(STATUS_MESSAGE, FIXTURE_BUS, values)
    values['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = self.packer.make_can_msg(STATUS_MESSAGE, bus, values)
    return FixtureFrame(address, data, bus)

  def unpack(self, frame: FixtureFrame) -> Status:
    if frame.address != self.message.address or frame.bus != FIXTURE_BUS or frame.extended or frame.rtr:
      raise ValueError('namespace')
    if len(frame.data) != self.message.size:
      raise ValueError('length')
    raw = {name: signal.get_raw_value(frame.data) for name, signal in self.message.sigs.items()}
    if defender_crc(frame.data[:7]) != raw['FRAME_CRC']:
      raise ValueError('crc')
    if raw['PROTOCOL_VERSION'] != 1:
      raise ValueError('version')
    # Structural decoding does not claim profile support or reason semantics.
    return Status(ReportedState(raw['STATUS_STATE']), raw['SESSION_SEQ_REF'], raw['SESSION_ID'],
                  raw['SUPPORTED_PROFILE_ID'], bool(raw['EXTERNAL_SELECTED']), raw['STATUS_REASON_RAW'])


@dataclass(frozen=True)
class Observation:
  status: Status
  received_ns: int
  processed_ns: int
  transport_bound_ns: int | None


class HostStatusFixture:
  """Observe expected test sessions; never generate a request/permission to actuate."""
  def __init__(self, *, epoch: int = 0, generation: int = 0, assumed_profiles: tuple[int, ...] = ()):
    bounded_int(epoch, (1 << 63) - 1, 'epoch')
    bounded_int(generation, (1 << 63) - 1, 'generation')
    for profile in assumed_profiles:
      if bounded_int(profile, 255, 'profile') == 0:
        raise ValueError('unsupported_profile_zero')
    self.codec = StatusCodec()
    self.epoch, self.generation = epoch, generation
    self.assumed_profiles = assumed_profiles
    self.now_ns = self.high_water_sid = 0
    self.session_id: int | None = None
    self.profile_id = self.baseline = self.opened_ns = 0
    self.gates = AssumedGates()
    self.reported_state: ReportedState | None = None
    self.ended = False
    self.end_reason: str | None = None
    self.last_observed: Observation | None = None
    self.last_accepted: Observation | None = None
    self.selected_order_ambiguous = False
    self.foreign_frames = self.ignored_regressions = 0

  def terminate(self, reason: str) -> str:
    if self.session_id is not None:
      self.ended = True
      if self.end_reason is None:
        self.end_reason = reason
    return reason

  def poll(self, now_ns: int, *, epoch: int, generation: int) -> str:
    try:
      bounded_int(now_ns, (1 << 63) - 1, 'now')
      bounded_int(epoch, (1 << 63) - 1, 'epoch')
      bounded_int(generation, (1 << 63) - 1, 'generation')
    except ValueError:
      return self.terminate('INVALID_CLOCK')
    if now_ns < self.now_ns or (epoch, generation) != (self.epoch, self.generation):
      self.gates = AssumedGates()
      return self.terminate('CLOCK_OR_GENERATION')
    self.now_ns = now_ns
    if self.ended:
      return 'ENDED'
    if self.session_id is None:
      return 'NO_EXPECTED_SESSION'
    if not self.gates.valid:
      return self.terminate('UNAVAILABLE')
    if self.reported_state != ReportedState.PERMITTED and now_ns - self.opened_ns >= PREPARE_NS:
      return self.terminate('PREPARE_EXPIRED')
    if self.last_accepted is not None:
      try:
        status_age_upper(now_ns=now_ns, received_ns=self.last_accepted.received_ns,
                         transport_bound_ns=self.last_accepted.transport_bound_ns,
                         current_epoch=epoch, received_epoch=self.epoch)
      except ValueError:
        return self.terminate('STATUS_EXPIRED')
    return 'OBSERVING'

  def register_open(self, session_id: int, baseline: int, profile_id: int, now_ns: int,
                    gates: AssumedGates = AssumedGates()) -> str:
    """Record a synthetic OPEN expectation; no packet is created or sent."""
    bounded_int(session_id, 0xFFFFFFFF, 'session_id')
    bounded_int(baseline, 15, 'baseline')
    bounded_int(profile_id, 255, 'profile')
    bounded_int(now_ns, (1 << 63) - 1, 'now')
    if now_ns < self.now_ns:
      return self.terminate('CLOCK_OR_GENERATION')
    self.now_ns = now_ns
    if self.session_id is not None and not self.ended:
      return 'SESSION_BUSY'
    if not gates.valid or profile_id == 0 or profile_id not in self.assumed_profiles:
      return 'UNAVAILABLE'
    if session_id <= self.high_water_sid:
      return 'SID_REUSE_OR_WRAP'
    self.high_water_sid = self.session_id = session_id
    self.baseline, self.profile_id, self.opened_ns = baseline, profile_id, now_ns
    self.gates = gates
    self.reported_state = None
    self.last_accepted = self.last_observed = None
    self.selected_order_ambiguous = self.ended = False
    self.end_reason = None
    return 'WAIT_READY'

  def lose_context(self, *, epoch: int, generation: int, now_ns: int) -> None:
    """Synthetic reset. Keep SID high-water only in RAM, not a real reset barrier."""
    for name, value in (('epoch', epoch), ('generation', generation), ('now', now_ns)):
      bounded_int(value, (1 << 63) - 1, name)
    self.terminate('CONTEXT_LOST')
    self.epoch, self.generation, self.now_ns = epoch, generation, now_ns
    self.gates = AssumedGates()

  def receive(self, frame: FixtureFrame, *, received_ns: int, now_ns: int, epoch: int, generation: int,
              transport_bound_ns: int | None) -> str:
    current = self.poll(now_ns, epoch=epoch, generation=generation)
    if frame.bus != FIXTURE_BUS or frame.address != self.codec.message.address:
      self.foreign_frames = min(self.foreign_frames + 1, 0xFFFFFFFF)
      return 'FOREIGN_NAMESPACE'
    try:
      status = self.codec.unpack(frame)
    except ValueError:
      return self.terminate('INVALID_ENVELOPE')
    self.last_observed = Observation(status, received_ns, now_ns, transport_bound_ns)
    if self.session_id is None:
      return 'NO_EXPECTED_SESSION'
    if status.session_id not in (0, self.session_id):
      self.foreign_frames = min(self.foreign_frames + 1, 0xFFFFFFFF)
      return 'FOREIGN_SID'
    if current != 'OBSERVING':
      return current
    try:
      status_age_upper(now_ns=now_ns, received_ns=received_ns, transport_bound_ns=transport_bound_ns,
                       current_epoch=epoch, received_epoch=self.epoch)
    except ValueError:
      return self.terminate('STATUS_AGE_UNKNOWN_OR_EXPIRED')
    if self.last_accepted is not None and received_ns < self.last_accepted.received_ns:
      return self.terminate('REORDERED_RECEIPT')
    if status.state == ReportedState.UNAVAILABLE or status.session_id == 0:
      return self.terminate('REMOTE_UNAVAILABLE')
    if status.profile_id != self.profile_id:
      return self.terminate('PROFILE_MISMATCH')
    if status.state == ReportedState.INHIBITED:
      return self.terminate('REMOTE_INHIBITED')
    if status.state == ReportedState.READY:
      if self.reported_state == ReportedState.PERMITTED:
        self.ignored_regressions = min(self.ignored_regressions + 1, 0xFFFFFFFF)
        return 'IGNORED_READY_REGRESSION'
      if status.sequence_ref != self.baseline:
        return self.terminate('READY_BASELINE_MISMATCH')
    elif self.reported_state is None:
      return self.terminate('PERMITTED_WITHOUT_READY')
    previous = self.last_accepted
    if previous is not None and previous.status.sequence_ref == status.sequence_ref:
      if previous.status.selected != status.selected:
        self.selected_order_ambiguous = True
    self.last_accepted = self.last_observed
    self.reported_state = status.state
    return 'OBSERVED_' + status.state.name
