from opendbc.can.dbc import DBC
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.values import CanBus

MESSAGE = "CRUISE_HUD_FLEXRAY_TO_OP"
BUS = CanBus.CAN2FLEXRAY
FREQUENCY_HZ = 20
TIMEOUT_NS = 200_000_000
LKAS_BUTTON_TIMEOUT_NS = 300_000_000
GAP_LEVEL_BY_RAW = (3, 2, 4, 1)


class CruiseHud:
  """Bench interpretation of the known Defender HUD combinations."""
  def __init__(self, dbc_name: str):
    self.message = DBC(dbc_name).name_to_msg[MESSAGE]
    self.signals = self.message.sigs
    self.counter: int | None = None
    self.received_ns = 0
    self.active: bool | None = None
    self.transport_valid = False
    self._speed_raw = 0
    self._gap_raw = 0

  @property
  def set_speed_kph(self) -> int:
    # H reflects the metric cluster setting. Publish only an active setting.
    if self.active is True and 0 < self._speed_raw < 0xFF:
      return self._speed_raw
    return 0

  @property
  def gap_level(self) -> int:
    return GAP_LEVEL_BY_RAW[self._gap_raw] if self.active is True else 0

  def expire(self, now_ns: int) -> None:
    if self.counter is not None and now_ns - self.received_ns >= TIMEOUT_NS:
      self.counter = None
      self.active = None
      self.transport_valid = False

  def receive(self, data: bytes, time_ns: int) -> None:
    if self.counter is not None and time_ns < self.received_ns:
      return
    self.expire(time_ns)
    if (len(data) != self.message.size or defender_crc(data[1:5]) != self.signals["CRC"].get_raw_value(data)
        or data[2] & 0xE0 or any(data[4:])):
      self.active = None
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
    self._speed_raw = self.signals["H_RAW"].get_raw_value(data)
    self._gap_raw = self.signals["GAP_RAW"].get_raw_value(data)
    on = self.signals["CRUISE_ON"].get_raw_value(data)
    off = self.signals["CRUISE_OFF"].get_raw_value(data)
    green = self.signals["GREEN"].get_raw_value(data)
    gray = self.signals["GRAY"].get_raw_value(data)
    mode = self.signals["MODE_RAW"].get_raw_value(data)
    if (on, off, green, gray, mode) == (1, 0, 1, 0, 3):
      self.active = True
    elif (on, off, green, gray, mode) in ((0, 1, 0, 0, 0), (0, 1, 0, 1, 6)):
      # The cluster displays cruise as inactive in mode 6 with Off and Gray set.
      self.active = False
    else:
      self.active = None
