"""PC-only future metadata/retirement scenarios, not the current Panda transport.

No USB encoder, publisher, driver or operational profile is defined here. Legacy
packets lack this metadata; queue modeling must explicitly assume its presence.
Every handoff bound and scope acknowledgment is a synthetic input, not evidence
that current hardware is fresh, reset or retired.
"""
from collections import deque
from dataclasses import dataclass, replace
from enum import Enum

from opendbc.car.landrover.tests.longitudinal_fixture import (
  REQUEST_BUDGET_NS, FixtureFrame, Kind, RequestCodec, TransitBudget, bounded_int,
)


@dataclass(frozen=True)
class QueuedRequest:
  frame: FixtureFrame
  budget: TransitBudget


class TimedStage:
  """Bounded proposed-metadata queue, with an independent local clock domain."""
  def __init__(self, *, capacity: int, domain: str, epoch: int, generation: int, session_id: int,
               assumed_metadata: bool = False):
    if not domain or not 1 <= bounded_int(capacity, 4096, 'capacity'):
      raise ValueError('stage')
    for name, value in (('epoch', epoch), ('generation', generation), ('session', session_id)):
      bounded_int(value, 0xFFFFFFFF, name)
    if session_id == 0:
      raise ValueError('session')
    self.capacity, self.domain, self.epoch = capacity, domain, epoch
    self.generation, self.session_id = generation, session_id
    self.assumed_metadata = assumed_metadata
    self.codec = RequestCodec()
    self.items: deque[QueuedRequest] = deque()
    self.ended = False
    self.drops = self.overflows = 0

  def _fresh(self, entry: QueuedRequest, now_ns: int) -> QueuedRequest:
    if self.ended or self.assumed_metadata is not True:
      raise ValueError('metadata_unavailable_or_ended')
    if entry.budget.origin.session_id != self.session_id or entry.budget.generation != self.generation:
      raise ValueError('session_or_generation')
    request = self.codec.unpack(entry.frame)
    if (request.kind != Kind.ACTIVE or request.session_id != entry.budget.origin.session_id or
        request.sequence != entry.budget.origin.sequence or entry.budget.remaining_ns > REQUEST_BUDGET_NS):
      raise ValueError('metadata_packet_pair_or_budget_inflation')
    budget = entry.budget.handoff(now_ns=now_ns, domain=self.domain, epoch=self.epoch,
                                  generation=self.generation, transfer_bound_ns=0,
                                  next_domain=self.domain, next_epoch=self.epoch, next_entry_ns=now_ns)
    return replace(entry, budget=budget)

  def admit(self, entry: QueuedRequest, now_ns: int) -> str:
    try:
      fresh = self._fresh(entry, now_ns)
    except ValueError:
      self.drops = min(self.drops + 1, 0xFFFFFFFF)
      return 'REJECTED_PROVENANCE_OR_AGE'
    if len(self.items) >= self.capacity:
      self.overflows = min(self.overflows + 1, 0xFFFFFFFF)
      return 'FULL'
    self.items.append(fresh)
    return 'QUEUED_FIXTURE'

  def move_to(self, destination: 'TimedStage', *, now_ns: int, transfer_bound_ns: int | None,
              destination_entry_ns: int) -> str:
    if not self.items:
      return 'EMPTY'
    try:
      entry = self._fresh(self.items[0], now_ns)
    except ValueError:
      self.items.popleft()
      self.drops = min(self.drops + 1, 0xFFFFFFFF)
      return 'EXPIRED_OR_INVALID_CONTEXT'
    if len(destination.items) >= destination.capacity:
      return 'DESTINATION_FULL'  # No ownership transfer or deadline renewal.
    try:
      budget = entry.budget.handoff(now_ns=now_ns, domain=self.domain, epoch=self.epoch,
                                    generation=self.generation, transfer_bound_ns=transfer_bound_ns,
                                    next_domain=destination.domain, next_epoch=destination.epoch,
                                    next_entry_ns=destination_entry_ns)
      candidate = replace(entry, budget=budget)
      # Destination domain/generation and metadata claims remain independent.
      result = destination.admit(candidate, destination_entry_ns)
    except ValueError:
      result = 'UNKNOWN_OR_EXPIRED_HANDOFF'
    self.items.popleft()
    if result != 'QUEUED_FIXTURE':
      self.drops = min(self.drops + 1, 0xFFFFFFFF)
    return result

  def take(self, now_ns: int) -> QueuedRequest | None:
    if not self.items:
      return None
    entry = self.items.popleft()
    try:
      return self._fresh(entry, now_ns)
    except ValueError:
      self.drops = min(self.drops + 1, 0xFFFFFFFF)
      return None

  def cancel(self) -> int:
    count = len(self.items)
    self.items.clear()
    self.ended = True
    return count  # Local queue cleanup only, not remote/physical retirement.


@dataclass(frozen=True)
class UsbOutcome:
  possibly_complete_packets: int
  partial_packet_bytes: int
  tainted: bool


class UsbWriteFixture:
  """Interpret one bulk result without retransmission or firmware-ACK claims."""
  def __init__(self, assumed_packet_lengths: tuple[int, ...]):
    if not 1 <= len(assumed_packet_lengths) <= 32:
      raise ValueError('bounded_packet_count')
    for size in assumed_packet_lengths:
      if not 1 <= bounded_int(size, 4096, 'packet_length'):
        raise ValueError('packet_length')
    self.lengths = assumed_packet_lengths
    self.outcome: UsbOutcome | None = None

  def finish(self, transferred: int, *, result_ok: bool) -> UsbOutcome:
    if self.outcome is not None:
      raise ValueError('bulk_result_already_recorded_no_replay')
    bounded_int(transferred, sum(self.lengths), 'transferred')
    remaining, complete = transferred, 0
    for size in self.lengths:
      if remaining < size:
        break
      complete += 1
      remaining -= size
    self.outcome = UsbOutcome(complete, remaining, result_ok is not True or transferred != sum(self.lengths))
    return self.outcome


class RetireScope(Enum):
  HOST_QUEUE = 'host_queue'
  MCU_ASSEMBLER = 'mcu_assembler'
  MCU_RING = 'mcu_ring'
  MCU_MAILBOX = 'mcu_mailbox'
  REMOTE_OWNER = 'remote_owner'
  REMOTE_OUTPUT = 'remote_output'


class RetirementFixture:
  """Separate per-owner *assumed* acknowledgments; none are inferred from USB."""
  def __init__(self, session_id: int, generation: int, assumed_owner_epochs: dict[RetireScope, int] | None = None):
    if bounded_int(session_id, 0xFFFFFFFF, 'sid') == 0:
      raise ValueError('sid')
    bounded_int(generation, 0xFFFFFFFF, 'generation')
    self.session_id, self.generation = session_id, generation
    self.expected_epochs = dict(assumed_owner_epochs or {})
    if not self.expected_epochs.keys() <= set(RetireScope):
      raise ValueError('scope')
    for epoch in self.expected_epochs.values():
      bounded_int(epoch, 0xFFFFFFFF, 'epoch')
    self.confirmed = dict.fromkeys(RetireScope, False)
    self.context_lost = False

  def acknowledge_fixture(self, scope: RetireScope, *, session_id: int, generation: int,
                          owner_epoch: int | None, no_old_commit: bool | None,
                          selected_ended: bool | None = None) -> bool:
    if (any(type(value) is not int for value in (session_id, generation, owner_epoch)) or
        self.context_lost or scope not in self.expected_epochs or owner_epoch is None or
        (session_id, generation, owner_epoch) != (self.session_id, self.generation, self.expected_epochs[scope])):
      return False
    self.confirmed[scope] = (no_old_commit is True and
                             (scope != RetireScope.REMOTE_OUTPUT or selected_ended is True))
    return self.confirmed[scope]

  def invalidate_context(self) -> None:
    self.context_lost = True
    self.confirmed = dict.fromkeys(RetireScope, False)

  @property
  def assumed_complete(self) -> bool:
    return not self.context_lost and all(self.confirmed.values())
