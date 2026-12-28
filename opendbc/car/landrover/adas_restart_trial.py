"""ADAS release/press and M63 semantic trial preparation; no wire or sender.

M63 is a restart-context hypothesis, not an established launch permission.
This historical one-shot policy is unregistered. Build13 uses adas_hold instead.
PC fixture opt-in cannot enable a runtime
controller or replace the original ADAS/LKAS button handling.
"""
from dataclasses import dataclass

from opendbc.can.dbc import DBC
from opendbc.car.landrover.landrovercan import defender_adas_crc8
from opendbc.car.landrover.values import CanBus


def restart_supported(firmware):
  return False  # Historical one-frame fixture only; never a build13 hold permission.


@dataclass(frozen=True)
class RestartContext:
  source_epoch: int
  observed_ns: int
  valid_until_ns: int
  acc_active: bool
  drive_selected: bool
  wheels_stopped: tuple[bool, bool, bool, bool]
  driver_gas: bool
  driver_brake: bool
  inputs_valid: bool
  panda_ready: bool
  m63_raw: int | None = None

  def eligible(self, now_ns):
    positive = (self.acc_active, self.drive_selected, self.inputs_valid, self.panda_ready)
    return (type(self.source_epoch) is int and self.source_epoch >= 0
            and type(self.observed_ns) is int and type(self.valid_until_ns) is int
            and 0 <= self.observed_ns <= now_ns < self.valid_until_ns
            and all(v is True for v in positive)
            and type(self.wheels_stopped) is tuple and len(self.wheels_stopped) == 4
            and all(v is True for v in self.wheels_stopped)
            and type(self.m63_raw) is int and self.m63_raw == 0
            and self.driver_gas is False and self.driver_brake is False)


@dataclass(frozen=True)
class RestartIntent:
  ordinal: int
  source_epoch: int
  button_received_ns: int
  created_ns: int
  deadline_ns: int
  field: str = 'DADC_CRUISE_CONTEXT_CANDIDATE.CRUISE_CONTEXT_M63_RAW'


class AdasRestartTrial:
  """One ephemeral intent; arming is explicit and lost on guard/epoch failure.

  `max_age_ns` and `request_bound_ns` are explicit PC test parameters, not OEM
  operational limits. The existing full byte1 CRC model is reused; arbitrary
  counter +1 is diagnostic only, as real observed presses can skip counts.
  """
  def __init__(self, *, max_age_ns, request_bound_ns, enable_fixture=False):
    if (any(type(n) is not int or n <= 0 for n in (max_age_ns, request_bound_ns))
        or type(enable_fixture) is not bool):
      raise ValueError('explicit_PC_parameters_required')
    self.message = DBC('landrover_defender_2023').name_to_msg['ADAS']
    self.max_age_ns, self.request_bound_ns = max_age_ns, request_bound_ns
    self.fixture = enable_fixture
    self.armed = False
    self.epoch = None
    self.last_now = None
    self.last = None
    self.released = False
    self.pending = None
    self.ordinal = 0
    self.reason = 'DISABLED'
    self.armed_at = None

  def cancel(self, reason='CANCELLED'):
    self.armed, self.released = False, False
    self.last, self.pending = None, None
    self.reason = reason

  def arm(self, now_ns, context, *, firmware=None):
    self.cancel()
    if type(now_ns) is not int or now_ns < 0 or not context.eligible(now_ns):
      self.reason = 'INVALID_CONTEXT'
      return False
    if not self.fixture and not restart_supported(firmware):
      self.reason = 'UNSUPPORTED_FIRMWARE'
      return False
    self.epoch, self.last_now = context.source_epoch, now_ns
    self.armed_at = now_ns
    self.armed, self.reason = True, 'WAIT_RELEASE_PC_ONLY'
    return True

  def tick(self, now_ns, context):
    if not self.armed:
      return None
    if (type(now_ns) is not int or now_ns < 0 or (self.last_now is not None and now_ns < self.last_now)
        or not context.eligible(now_ns) or context.source_epoch != self.epoch):
      self.cancel('CONTEXT_OR_CLOCK_LOST')
      return None
    self.last_now = now_ns
    if self.last is not None and now_ns - self.last[0] >= self.max_age_ns:
      self.cancel('BUTTON_EXPIRED')
      return None
    if self.pending is not None and now_ns >= self.pending.deadline_ns:
      self.cancel('REQUEST_EXPIRED')
    return self.pending

  def take_attempt(self, now_ns, context):
    """Retire once before output, including an uncertain/failed output attempt.

    An explicit new arm and release/press are required for another intent.
    No retry/ACK or actual FlexRay editing is implemented by this boundary.
    """
    intent = self.tick(now_ns, context)
    if intent is not None:
      self.cancel('ATTEMPT_CONSUMED')
    return intent

  def receive(self, address, bus, data, received_ns, now_ns, context, *, valid=True):
    if address != self.message.address or bus != CanBus.UNDERBODY:
      return self.tick(now_ns, context)
    self.tick(now_ns, context)
    if not self.armed:
      return None
    if (valid is not True or not isinstance(data, bytes) or len(data) != self.message.size
        or type(received_ns) is not int or not max(context.observed_ns, self.armed_at) <= received_ns <= now_ns
        or now_ns - received_ns >= self.max_age_ns):
      self.cancel('INVALID_OR_STALE_BUTTON')
      return None
    sigs = self.message.sigs
    # Fixed protocol checksum input, not duplicate signal/bit interpretation.
    if defender_adas_crc8(data[1]) != sigs['NEW_SIGNAL_1'].get_raw_value(data):
      self.cancel('CRC_MODEL_MISMATCH')
      return None
    previous = self.last
    if previous is not None and received_ns <= previous[0]:
      if received_ns == previous[0] and data == previous[2]:
        self.reason = 'DUPLICATE'
        return self.pending
      self.cancel('OLD_OR_CONFLICTING_BUTTON')
      return None
    down = bool(sigs['ADAS_BTN'].get_raw_value(data))
    self.last = (received_ns, down, data)
    if not down:
      self.released = True
      self.reason = 'RELEASE_OBSERVED'
    elif previous is not None and not previous[1] and self.released:
      self.released = False
      if self.pending is None:
        self.ordinal += 1
        deadline = min(now_ns + self.request_bound_ns, context.valid_until_ns)
        self.pending = RestartIntent(self.ordinal, self.epoch, received_ns, now_ns, deadline)
        self.reason = 'M63_HYPOTHESIS_PC_ONLY'
      else:
        self.reason = 'BUSY_NO_EXTENSION'
    else:
      self.released = False
      self.reason = 'HELD_OR_INITIAL_PRESS'
    return self.pending
