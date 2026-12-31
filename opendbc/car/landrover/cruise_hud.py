from opendbc.can.dbc import DBC
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.values import CanBus

MESSAGE = "CRUISE_HUD_FLEXRAY_TO_OP"
BUS = CanBus.CAN2FLEXRAY
FREQUENCY_HZ = 20
TIMEOUT_NS = 200_000_000
LKAS_BUTTON_TIMEOUT_NS = 300_000_000
GAP_LEVEL_BY_RAW = (3, 2, 4, 1)
UNIT_MESSAGE = "DisplayUnits"
UNIT_BUS = CanBus.UNDERBODY
# Display-only freshness budget, not an OEM frame-period specification.
UNIT_TIMEOUT_NS = 500_000_000


class DisplayUnits:
  def __init__(self, dbc_name: str):
    self.message = DBC(dbc_name).name_to_msg[UNIT_MESSAGE]
    self.signal = self.message.sigs['DISPLAY_UNIT_IMPERIAL_RAW']
    self.received_ns: int | None = None
    self.imperial: bool | None = None

  def receive(self, data: bytes, time_ns: int) -> None:
    if len(data) != self.message.size or (self.received_ns is not None and time_ns < self.received_ns):
      return
    value = bool(self.signal.get_raw_value(data))
    if self.received_ns == time_ns and self.imperial != value:
      self.imperial = None  # Conflicting same-time observations need a later sample.
    else:
      self.imperial = value
    self.received_ns = time_ns

  def expire(self, now_ns: int) -> None:
    if self.received_ns is not None and now_ns - self.received_ns >= UNIT_TIMEOUT_NS:
      self.imperial = None
      self.received_ns = None


class CruiseHud:
  """Bench interpretation of the known Defender HUD combinations."""
  def __init__(self, dbc_name: str):
    self.message = DBC(dbc_name).name_to_msg[MESSAGE]
    self.signals = self.message.sigs
    self.counter: int | None = None
    self.received_ns = 0
    self.active: bool | None = None
    self.lateral_hold = False
    self.transport_valid = False
    self._speed_raw = 0
    self._gap_raw = 0
    self.format_version: int | None = None
    self._imperial: bool | None = None
    self.units = DisplayUnits(dbc_name)

  @property
  def unit_imperial(self) -> bool | None:
    if not self.transport_valid:
      return None
    # New metadata is authoritative, including explicit UNKNOWN. Only legacy
    # reports use the latest fresh CAN0 unit and are corrected on each update.
    return self.units.imperial if self.format_version == 0 else self._imperial

  @property
  def unit_source(self) -> str | None:
    if self.unit_imperial is None:
      return None
    return 'can0' if self.format_version == 0 else 'can1'

  @property
  def set_speed_mps(self) -> float | None:
    unit = self.unit_imperial
    if self.active is True and 0 < self._speed_raw < 0xFF and unit is not None:
      return self._speed_raw * (CV.MPH_TO_MS if unit else CV.KPH_TO_MS)
    return None

  @property
  def set_speed_kph(self) -> float:
    speed = self.set_speed_mps
    return speed * CV.MS_TO_KPH if speed is not None else 0.

  @property
  def gap_level(self) -> int:
    return GAP_LEVEL_BY_RAW[self._gap_raw] if self.active is True else 0

  def expire(self, now_ns: int) -> None:
    self.units.expire(now_ns)
    if self.counter is not None and now_ns - self.received_ns >= TIMEOUT_NS:
      self.counter = None
      self.active = None
      self.lateral_hold = False
      self.transport_valid = False
      self.format_version = None
      self._imperial = None

  def receive(self, data: bytes, time_ns: int) -> None:
    if self.counter is not None and time_ns < self.received_ns:
      return
    self.expire(time_ns)
    if len(data) != self.message.size:
      self.active = None
      self.lateral_hold = False
      self.transport_valid = False
      return
    raw = {name: signal.get_raw_value(data) for name, signal in self.signals.items()}
    version, unit_valid, imperial = raw['HUD_FORMAT_VERSION'], raw['H_UNIT_VALID'], raw['H_UNIT_IMPERIAL_RAW']
    # Extension fields do not gate the unchanged ACC/LKAS core. Unknown unit
    # formats remain unavailable for speed conversion, rather than guessing.
    if defender_crc(data[1:5]) != raw['CRC']:
      self.active = None
      self.lateral_hold = False
      self.transport_valid = False
      return
    counter = self.signals["ROLLING_COUNTER"].get_raw_value(data)
    if self.counter is not None:
      delta = (counter - self.counter) & 0xF
      if not 1 <= delta <= 7:
        return
    self.counter = counter
    self.received_ns = time_ns
    self.transport_valid = True
    self.format_version = version
    self._imperial = bool(imperial) if version == 1 and unit_valid else None
    self._speed_raw = self.signals["H_RAW"].get_raw_value(data)
    self._gap_raw = self.signals["GAP_RAW"].get_raw_value(data)
    on = self.signals["CRUISE_ON"].get_raw_value(data)
    off = self.signals["CRUISE_OFF"].get_raw_value(data)
    green = self.signals["GREEN"].get_raw_value(data)
    gray = self.signals["GRAY"].get_raw_value(data)
    mode = self.signals["MODE_RAW"].get_raw_value(data)
    # The observed green override report belongs to the same active ACC
    # session as normal green. Returning from override is not a new enable.
    # The observed ASL-related 00/mode0 or mode6 and gray mode6 transitions
    # may retain separately established LKAS. Their ACC meaning is unknown;
    # neither startup nor recovery in these reports creates an enable request.
    self.lateral_hold = (on, off, green, gray, mode) in (
      (1, 0, 0, 1, 6), (0, 0, 0, 0, 6), (0, 0, 0, 0, 0), (1, 1, 0, 1, 6),
    )
    if (on, off, green, gray, mode) in ((1, 0, 1, 0, 3), (1, 1, 1, 0, 6)):
      self.active = True
    elif (on, off, green, gray, mode) in ((0, 1, 0, 0, 0), (0, 1, 0, 1, 0), (0, 1, 0, 1, 6)):
      # Off+Gray mode 0 precedes the first SET; mode 6 follows cancellation.
      # Neither report itself requests ACC or steering activation.
      self.active = False
    else:
      self.active = None
