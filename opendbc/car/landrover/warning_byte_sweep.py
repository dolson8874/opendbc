"""Bounded per-byte sweep preparation; no CAN sender or firmware authorization.

The controller adapter must recheck current vehicle/firmware/Panda eligibility
on every tick. A timestamped output describes a host request, never ECU effect.
"""
from dataclasses import dataclass
from functools import cached_property

from opendbc.car.landrover.warning_byte_trial import ByteTrial, _payload_names
from opendbc.car.landrover.warning_coordinate_trial import CoordinateTrial, layout

HOLD_NS = 2_000_000_000  # Existing destination maximum, never extended by heartbeat.
NEUTRAL_NS = 1_000_000_000  # Film a baseline; exceeds the protocol's 200ms minimum.
PROGRESS_NS = 200_000_000


@dataclass(frozen=True)
class ByteSweepPlan:
  selector: int
  payload_index: int
  first: int = 0
  last: int = 255
  step: int = 1

  def __post_init__(self):
    if (type(self.selector) is not int or self.selector not in (1, 2)
        or type(self.payload_index) is not int or not 0 <= self.payload_index < len(_payload_names(layout()[0]))
        or any(type(v) is not int for v in (self.first, self.last, self.step))
        or not 0 <= self.first <= self.last <= 255 or not 1 <= self.step <= 255):
      raise ValueError('invalid_byte_sweep_plan')
    if not self.cases:
      raise ValueError('no_permitted_values')

  @property
  def byte_name(self):
    return _payload_names(layout()[0])[self.payload_index]

  @cached_property
  def mask(self):
    signal = layout()[0].sigs[self.byte_name]
    mask = 0
    for bit in range(signal.size):
      try:
        CoordinateTrial(self.selector, signal.start_bit + bit, 1, 'intel', 0)
      except ValueError:
        continue
      mask |= 1 << bit
    return mask

  @cached_property
  def _enumerated(self):
    cases, excluded = [], []
    mask = self.mask
    for value in range(self.first, self.last + 1, self.step):
      try:
        cases.append(ByteTrial(self.selector, self.byte_name, mask, value, 'MASKED_SET'))
      except ValueError as error:
        excluded.append((value, str(error)))
    return tuple(cases), tuple(excluded)

  def enumerate(self):
    return self._enumerated

  @property
  def cases(self):
    return self.enumerate()[0]

  def fields(self):
    return dict(selector=self.selector, payloadIndex=self.payload_index, first=self.first, last=self.last, step=self.step)


@dataclass(frozen=True)
class SweepOutput:
  trial: ByteTrial | None
  token: int
  case_index: int | None
  state: str
  phase_started_ns: int
  deadline_ns: int


class ByteSweepRun:
  """In-memory schedule only: no persisted arm, catch-up, resume or token reset."""
  def __init__(self):
    self.plan = None
    self.cases = ()
    self.index = -1
    self.state = 'IDLE'
    self.reason = 'NOT_STARTED'
    self.phase_started = self.deadline = 0
    self.last_now = None
    self.token = 0
    self.epoch = None
    self.last_token = None

  @property
  def running(self):
    return self.state in ('NEUTRAL', 'ACTIVE')

  def stop(self, reason='CANCELLED'):
    self.state, self.reason, self.token = 'STOPPED', reason, 0
    self.deadline = 0

  def start(self, plan, now_ns, *, eligible, source_epoch):
    if (not isinstance(plan, ByteSweepPlan) or type(now_ns) is not int or now_ns < 0
        or type(source_epoch) is not int or not 0 <= source_epoch <= now_ns):
      raise ValueError('invalid_sweep_start')
    if self.running or eligible is not True:
      return False
    self.plan, self.cases, self.index = plan, plan.cases, -1
    self.state, self.reason, self.token = 'NEUTRAL', 'BASELINE', 0
    self.phase_started, self.deadline = now_ns, now_ns + NEUTRAL_NS
    self.last_now, self.epoch = now_ns, source_epoch
    return True

  def tick(self, now_ns, *, eligible, source_epoch, allocate_token):
    if type(now_ns) is not int or now_ns < 0:
      self.stop('BAD_CLOCK')
      raise ValueError('invalid_sweep_time')
    if self.running:
      if self.last_now is None or not 0 <= now_ns - self.last_now < PROGRESS_NS:
        self.stop('CLOCK_RESET_OR_PROCESS_GAP')
      elif type(source_epoch) is not int or source_epoch != self.epoch:
        self.stop('SOURCE_EPOCH_CHANGED')
      elif eligible is not True:
        self.stop('CONTEXT_LOST')
      elif now_ns >= self.deadline:
        if self.state == 'ACTIVE':
          self.state, self.reason, self.token = 'NEUTRAL', 'BETWEEN_VALUES', 0
          self.phase_started, self.deadline = now_ns, now_ns + NEUTRAL_NS
        elif self.index + 1 == len(self.cases):
          self.state, self.reason, self.token = 'COMPLETE', 'COMPLETE_NOT_ACKNOWLEDGED', 0
          self.deadline = 0
        else:
          # Consume a fresh nonzero event token before making the case executable.
          # Allocation exceptions stop the whole run; never retry a prior value.
          try:
            token = allocate_token()
            if type(token) is not int or not 1 <= token <= 255:
              raise ValueError('invalid_byte_event_token')
            if self.last_token is not None and not 1 <= (token - self.last_token) % 256 <= 127:
              raise ValueError('stale_byte_event_token')
          except Exception:
            self.stop('TOKEN_ERROR')
            raise
          self.index += 1
          self.last_token = token
          self.token = token
          self.state, self.reason = 'ACTIVE', 'HOST_REQUEST_NOT_ACKNOWLEDGED'
          self.phase_started, self.deadline = now_ns, now_ns + HOLD_NS
    self.last_now = now_ns
    active = self.state == 'ACTIVE'
    return SweepOutput(self.cases[self.index] if active else None, self.token if active else 0,
                       self.index if self.index >= 0 else None, self.state, self.phase_started, self.deadline)
