import os
import time
from collections import Counter
from dataclasses import dataclass, field
from typing import NamedTuple

from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RadarLayout, SlotMetadata
from opendbc.car.landrover.values import DBC as LANDROVER_DBC

SCAN_TIMEOUT_NS = 200_000_000


class SlotEstimate(NamedTuple):
  mono_time_ns: int
  range_est_m: float
  relative_speed_est_mps: float
  lateral_raw: int


@dataclass
class RadarScan:
  start_ns: int
  counter: int
  seen: set[int] = field(default_factory=set)
  member2: dict[int, tuple[int, bytes]] = field(default_factory=dict)
  slot_metadata: dict[int, bytes] = field(default_factory=dict)
  corrupt: bool = False
  raw: dict[int, bytes] = field(default_factory=dict)
  member3_time_ns: dict[int, int] = field(default_factory=dict)
  completed_ns: int = 0
  closed_ns: int | None = None
  invalid_reason: str | None = None


class SlotReceipt(NamedTuple):
  member2_ns: int
  member3_ns: int
  completed_ns: int
  closed_ns: int


class ScanResult(NamedTuple):
  state: str
  reason: str | None
  counter: int
  start_ns: int
  completed_ns: int
  closed_ns: int | None
  observed_ns: int
  time_kind: str
  slot: int | None = None


class RadarScanDecoder:
  def __init__(self, dbc_name: str, *, capture_slot_metadata: bool = False):
    self.layout = RadarLayout(dbc_name)
    self.slot_member2 = tuple(members[2] for members in self.layout.slots)
    self.member2_addresses = frozenset(self.slot_member2)
    self.metadata_addresses = frozenset(
      members[i] for members in self.layout.slots for i in (0, 1, 3, 4)
    ) if capture_slot_metadata else frozenset()
    self.current: RadarScan | None = None
    self.latest: RadarScan | None = None
    self.last_ns = 0
    self.last_result: ScanResult | None = None
    self.result_counts: Counter[str] = Counter()
    self._previous_sequence: tuple[int, int] | None = None
    self.member3_addresses = frozenset(members[3] for members in self.layout.slots)

  def expire(self, mono_time_ns: int) -> None:
    if self.current is not None and mono_time_ns - self.current.start_ns > SCAN_TIMEOUT_NS:
      scan = self.current
      self._result(scan, 'stale', 'SCAN_TIMEOUT', mono_time_ns, time_kind='timeout')
      self.current = None
      self._previous_sequence = None
    if self.latest is not None and mono_time_ns - self.latest.start_ns > SCAN_TIMEOUT_NS:
      self.latest = None

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> None:
    for mono_time_ns, frames in can_packets:
      if mono_time_ns < self.last_ns:
        continue
      self.last_ns = mono_time_ns
      self.expire(mono_time_ns)
      for address, data, source in frames:
        if source != RADAR_BUS:
          continue
        message = self.layout.messages.get(address)
        if message is None:
          continue
        length_ok = len(data) == message.size
        if address == self.layout.scan_header:
          scan = self.current
          self.latest = None
          self.current = None
          if not length_ok:
            self._previous_sequence = None
            self._result(scan or RadarScan(mono_time_ns, -1), 'invalid', 'HEADER_DLC', mono_time_ns, time_kind='invalid_header')
            continue
          counter = message.sigs["COUNTER_LOW4_RAW"].get_raw_value(data)
          if scan is not None:
            self._close(scan, counter, mono_time_ns)
          self.current = RadarScan(mono_time_ns, counter, {address}, raw={address: bytes(data)})
          continue

        scan = self.current
        if scan is None or scan.corrupt:
          continue
        if not length_ok or message.sigs["COUNTER_LOW4_RAW"].get_raw_value(data) != scan.counter or address in scan.seen:
          scan.corrupt = True
          scan.invalid_reason = ('DLC' if not length_ok else 'DUPLICATE_MEMBER' if address in scan.seen else 'MEMBER_COUNTER')
          continue
        scan.seen.add(address)
        data = bytes(data)
        scan.raw[address] = data
        if address in self.member3_addresses:
          scan.member3_time_ns[address] = mono_time_ns
        if len(scan.seen) == len(self.layout.messages):
          scan.completed_ns = mono_time_ns
        if address in self.member2_addresses:
          scan.member2[address] = (mono_time_ns, data)
        elif address in self.metadata_addresses:
          scan.slot_metadata[address] = data

  def _result(self, scan: RadarScan, state: str, reason: str | None, observed_ns: int, slot: int | None = None,
              *, closed_ns: int | None = None, time_kind: str) -> None:
    # A timeout/fault observation is not a received closing header.
    scan.closed_ns = closed_ns
    self.last_result = ScanResult(state, reason, scan.counter, scan.start_ns, scan.completed_ns,
                                  closed_ns, observed_ns, time_kind, slot)
    self.result_counts[reason or state] += 1

  def _close(self, scan: RadarScan, next_counter: int, closed_ns: int) -> None:
    error, error_slot = scan.invalid_reason, None
    state = 'invalid'
    sequence = None
    if not scan.corrupt:
      if len(scan.seen) != len(self.layout.messages):
        state, error = 'incomplete', 'MISSING_MEMBERS'
      elif closed_ns <= scan.start_ns or ((next_counter - scan.counter) & 0xf) != 1:
        error = 'NEXT_COUNTER'
      else:
        issue = self.layout.integrity_error(scan.raw)
        if issue is not None:
          error, error_slot = issue
        else:
          sequence = self.layout.publication_counter(scan.raw)
          previous = self._previous_sequence
          if previous is not None and ((sequence - previous[1]) & 0xff) != 1:
            error = 'PUBLICATION_SEQUENCE'
          else:
            state, error = 'complete', None
    # A CRC-valid publication with a sequence jump establishes a new baseline;
    # reject that publication once, then require the next consecutive sequence.
    self._previous_sequence = (scan.start_ns, sequence) if sequence is not None else None
    self._result(scan, state, error, closed_ns, error_slot, closed_ns=closed_ns, time_kind='next_header')
    if state == 'complete':
      self.latest = scan

  def slot_receipt(self, slot: int) -> SlotReceipt | None:
    scan = self.latest
    if scan is None or scan.closed_ns is None or not 0 <= slot < len(self.slot_member2):
      return None
    members = self.layout.slots[slot]
    return SlotReceipt(scan.member2[members[2]][0], scan.member3_time_ns[members[3]],
                       scan.completed_ns, scan.closed_ns)

  def slot_metadata(self, slot: int) -> SlotMetadata | None:
    if self.latest is None or not 0 <= slot < len(self.layout.slots):
      return None
    return self.layout.slot_metadata(self.latest.raw, slot)

  def slot_estimate(self, slot: int) -> SlotEstimate | None:
    if self.latest is None or not 0 <= slot < len(self.slot_member2):
      return None
    address = self.slot_member2[slot]
    mono_time_ns, data = self.latest.member2[address]
    sigs = self.layout.messages[address].sigs
    distance = sigs["RANGE_EST_M"]
    speed = sigs["REL_SPEED_EST_MPS"]
    return SlotEstimate(mono_time_ns,
                        distance.get_raw_value(data) * distance.factor + distance.offset,
                        speed.get_raw_value(data) * speed.factor + speed.offset,
                        sigs["LATERAL_I51_U11_RAW"].get_raw_value(data))


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    dbc_name = LANDROVER_DBC[CP.carFingerprint].get(Bus.radar)
    self.decoder = RadarScanDecoder(dbc_name) if dbc_name is not None else None
    self.replay = 'REPLAY' in os.environ

  def update(self, can_packets):
    if self.decoder is not None:
      self.decoder.update(can_packets)
      if not can_packets and not self.replay:
        self.decoder.expire(time.monotonic_ns())
    # Range origin, lateral geometry and target lifetimes still require validation.
    # Preserve the vision-only lead until we can populate all RadarPoint fields.
    return super().update(can_packets)
