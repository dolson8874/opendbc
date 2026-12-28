"""Validated one-shot state and fields for the existing Defender HUD publisher."""
from dataclasses import dataclass
from opendbc.car.landrover.warning_test_modes import Mode, operation_for_mode, wire_operations

LEGACY_IDLE = 0x00
CANCEL = 0x10
START = 0x11
MAX_DURATION_NS = 3_000_000_000


@dataclass(frozen=True)
class WarningTestCommand:
  operation: int = LEGACY_IDLE
  request: int = 0

  def __post_init__(self):
    if type(self.operation) is not int or self.operation not in (LEGACY_IDLE, CANCEL, *wire_operations().values()):
      raise ValueError('Unsupported warning test operation')
    if type(self.request) is not int or not 0 <= self.request <= 255:
      raise ValueError('Warning test request must be uint8')

  def dbc_values(self):
    return {'WARNING_TEST_COMMAND': self.operation, 'WARNING_TEST_REQUEST': self.request}


class WarningTestRequest:
  """Ephemeral one-shot. The caller must verify fresh vehicle/Panda guards.

  No firmware version is assumed supported here. START requires an explicit
  menu action and both guards; recovering guards alone cannot resume a test.
  FPGA watchdog/consumed-number/CDC handling remains the receiver's duty.
  """
  def __init__(self):
    self.request = 0
    self.mode = Mode.HANDS_DISPLAY
    self.deadline = None
    self.last_time = None
    self.reason = 'IDLE'

  def cancel(self, reason='CANCELLED'):
    self.deadline = None
    self.reason = reason

  def _update(self, now_ns, supported, allowed):
    if type(now_ns) is not int or now_ns < 0:
      self.cancel('BAD_TIME')
      raise ValueError('Expected non-negative monotonic nanoseconds')
    if type(supported) is not bool or type(allowed) is not bool:
      self.cancel('BAD_GUARD')
      raise ValueError('Expected explicit boolean support and eligibility')
    if self.last_time is not None and now_ns < self.last_time:
      self.cancel('CLOCK_RESET')
      self.last_time = now_ns
      return False
    self.last_time = now_ns
    if not supported:
      self.cancel('UNSUPPORTED')
      return False
    if not allowed:
      self.cancel('NOT_ALLOWED')
      return False
    if self.deadline is not None and now_ns >= self.deadline:
      self.cancel('EXPIRED')
    return True

  def start(self, now_ns, *, supported=False, allowed=False, request_number=None, deadline_ns=None, mode=Mode.HANDS_DISPLAY):
    selected = Mode(mode)
    if not self._update(now_ns, supported, allowed):
      return False
    if selected not in wire_operations():
      self.cancel('UNASSIGNED_WIRE')
      return False
    if self.deadline is not None:
      return False  # Repeated clicks must not extend or queue another test.
    if request_number is not None and (type(request_number) is not int or not 0 <= request_number <= 255):
      raise ValueError('Warning test request must be uint8')
    if deadline_ns is not None and (type(deadline_ns) is not int or not now_ns < deadline_ns <= now_ns + MAX_DURATION_NS):
      raise ValueError('Warning test deadline exceeds the one-shot bound')
    self.request = (self.request + 1) & 255 if request_number is None else request_number
    self.mode = selected
    self.deadline = now_ns + MAX_DURATION_NS if deadline_ns is None else deadline_ns
    self.reason = 'ACTIVE'
    return True

  def command(self, now_ns, *, supported=False, allowed=False):
    eligible = self._update(now_ns, supported, allowed)
    if not supported:
      return WarningTestCommand()  # Legacy packets remain exactly zero-filled.
    return WarningTestCommand(operation_for_mode(self.mode) if eligible and self.deadline is not None else CANCEL, self.request)
