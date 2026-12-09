from typing import NamedTuple

from opendbc.can import CANDefine
from opendbc.can.dbc import DBC as DbcLayout
from opendbc.car import Bus
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.values import CAR, DBC, CanBus


# Display-only receive timeout; not an OEM validity rule.
DISPLAY_TIMEOUT_NS = 500_000_000


class GearObservation(NamedTuple):
  candidate_raw: int | None = None
  candidate_ns: int = 0
  selector: str | None = None
  selector_ns: int = 0

  def candidate_current(self, now_ns: int) -> bool:
    return self.candidate_raw is not None and 0 <= now_ns - self.candidate_ns < DISPLAY_TIMEOUT_NS

  def selector_current(self, now_ns: int) -> bool:
    return self.selector is not None and 0 <= now_ns - self.selector_ns < DISPLAY_TIMEOUT_NS


class GearCandidateDecoder:
  """Read-only CAN0 display observations, independent of driving gear validation."""

  def __init__(self):
    dbc_name = DBC[CAR.LANDROVER_DEFENDER_2023][Bus.pt]
    layout = DbcLayout(dbc_name)
    self.candidate = layout.name_to_msg['GearCandidate']
    self.selector = layout.name_to_msg['GearPRND']
    self.sport_labels = CANDefine(dbc_name).dv['GearPRND']['SPORT_GEAR_DISPLAY_CODE']
    self.observation = GearObservation()
    self.last_ns = 0

  def update(self, mono_time_ns: int, frames: list[CanData]) -> None:
    if mono_time_ns < self.last_ns:
      return
    self.last_ns = mono_time_ns
    observation = self.observation
    for address, data, source in frames:
      if source != CanBus.UNDERBODY:
        continue
      if address == self.candidate.address and len(data) == self.candidate.size:
        raw = self.candidate.sigs['GEAR_CODE_CANDIDATE_RAW'].get_raw_value(data)
        observation = observation._replace(candidate_raw=raw, candidate_ns=mono_time_ns)
      elif address == self.selector.address and len(data) == self.selector.size:
        # Keep the DBC sport display context separate from the 0x18D candidate.
        prnd = self.selector.sigs['PRND'].get_raw_value(data)
        label = {0: 'P', 1: 'R', 2: 'N', 3: 'D'}.get(prnd)
        if prnd == 3 and data[3] & 15 == 8:
          code = self.selector.sigs['SPORT_GEAR_DISPLAY_CODE'].get_raw_value(data)
          label = ('S Auto' if code == 0 else self.sport_labels.get(code)) if data[4] & 0xc0 == 0 else None
        elif prnd == 3 and data[3] & 15 != 4:
          label = None
        observation = observation._replace(selector=label, selector_ns=mono_time_ns)
    self.observation = observation
