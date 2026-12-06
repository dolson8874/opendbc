import os
import time
from dataclasses import dataclass, field
from typing import NamedTuple

from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.landrover.radar_dbc import RADAR_BUS, RadarLayout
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

  def expire(self, mono_time_ns: int) -> None:
    if self.current is not None and mono_time_ns - self.current.start_ns > SCAN_TIMEOUT_NS:
      self.current = None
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
            continue
          counter = message.sigs["COUNTER_LOW4_RAW"].get_raw_value(data)
          if (scan is not None and not scan.corrupt and len(scan.seen) == len(self.layout.messages)
              and mono_time_ns > scan.start_ns and ((counter - scan.counter) & 0xF) == 1):
            self.latest = scan
          self.current = RadarScan(mono_time_ns, counter, {address})
          continue

        scan = self.current
        if scan is None or scan.corrupt:
          continue
        if not length_ok or message.sigs["COUNTER_LOW4_RAW"].get_raw_value(data) != scan.counter or address in scan.seen:
          scan.corrupt = True
          continue
        scan.seen.add(address)
        if address in self.member2_addresses:
          scan.member2[address] = (mono_time_ns, data)
        elif address in self.metadata_addresses:
          scan.slot_metadata[address] = data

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
