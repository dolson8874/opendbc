"""One local pending target, before DBC packing; not a sender or authorization.

The caller must supply a qualified origin timestamp in the same monotonic clock
as now_ns and an explicitly chosen age bound. No operational bound is provided.
Use one instance per externally authorized activation; it cannot be reopened.
INACTIVE preparation, driver/restart gates and SID/sequence assignment remain
the caller's responsibility. Assign a wire sequence only after taking a target,
not for coalesced offers. This local check says nothing about downstream age,
USB completion, CAN delivery, FPGA acceptance or command retirement.
"""
import math
from dataclasses import dataclass

from opendbc.car.landrover.defender_longitudinal_can import RequestKind


@dataclass(frozen=True)
class PendingRequest:
  kind: RequestKind
  acceleration_mps2: float
  generated_ns: int


class DefenderLongitudinalPending:
  def __init__(self, *, max_origin_age_ns: int):
    if type(max_origin_age_ns) is not int or max_origin_age_ns <= 0:
      raise ValueError('max_origin_age_ns')
    self._max_age_ns = max_origin_age_ns
    self._last_now_ns = -1
    self._last_origin_ns = -1
    self._pending: PendingRequest | None = None
    self._closed = False
    self.last_reason = 'EMPTY'

  def abort(self, reason: str) -> None:
    """Discard local work after input/transport failure; do not infer rollback."""
    self._pending = None
    self._closed = True
    self.last_reason = reason

  def _clock(self, now_ns: int) -> bool:
    if self._closed and self._pending is None:
      return False
    if type(now_ns) is not int or now_ns < 0 or now_ns < self._last_now_ns:
      self.abort('INVALID_OR_BACKWARD_CLOCK')
      return False
    self._last_now_ns = now_ns
    return True

  def _origin(self, generated_ns: int, now_ns: int, *, cancel: bool) -> bool:
    if type(generated_ns) is not int or not 0 <= generated_ns <= now_ns:
      self.abort('INVALID_OR_FUTURE_ORIGIN')
      return False
    # A cancel from the same observation wins over its active target. Older
    # source observations cannot replace a newer target or renew its deadline.
    if generated_ns < self._last_origin_ns or (generated_ns == self._last_origin_ns and not cancel):
      self.last_reason = 'DUPLICATE_OR_OLDER_ORIGIN'
      return False
    if now_ns - generated_ns >= self._max_age_ns:
      self.abort('ORIGIN_EXPIRED')
      return False
    return True

  def offer(self, acceleration_mps2: float, *, generated_ns: int, now_ns: int) -> bool:
    if self._closed or not self._clock(now_ns):
      return False
    value = acceleration_mps2
    try:
      valid = not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
    except OverflowError:
      valid = False
    if not valid:
      self.abort('INVALID_TARGET')
      return False
    if not self._origin(generated_ns, now_ns, cancel=False):
      return False
    self._last_origin_ns = generated_ns
    self._pending = PendingRequest(RequestKind.ACTIVE, value, generated_ns)
    self.last_reason = 'PENDING_ACTIVE'
    return True

  def cancel(self, *, generated_ns: int, now_ns: int) -> bool:
    if self._closed or not self._clock(now_ns) or not self._origin(generated_ns, now_ns, cancel=True):
      return False
    self._last_origin_ns = generated_ns
    self._pending = PendingRequest(RequestKind.CANCEL, 0, generated_ns)
    self._closed = True
    self.last_reason = 'PENDING_CANCEL'
    return True

  def take(self, *, now_ns: int) -> PendingRequest | None:
    """Consume at most once at the local handoff, retaining the original time."""
    if not self._clock(now_ns):
      return None
    request = self._pending
    if request is None:
      return None
    if now_ns - request.generated_ns >= self._max_age_ns:
      self.abort('ORIGIN_EXPIRED')
      return None
    self._pending = None
    self.last_reason = 'TAKEN_LOCALLY'
    return request
