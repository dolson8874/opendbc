"""Read-only FlexRay display candidates; never an input to vehicle control."""
from dataclasses import dataclass
from functools import lru_cache

from opendbc.can.dbc import DBC

MESSAGE = 'OEM_STEERING_WARNING_FLEXRAY'
SOURCE = 6
# Host display freshness budget, not an OEM timeout or hands-on specification.
TIMEOUT_NS = 200_000_000
VERSION = 1
C2_RAW_VERSION = 1


@lru_cache(maxsize=2)
def _table(width, polynomial):
  mask = (1 << width) - 1
  result = []
  for value in range(256):
    crc = value << (width - 8)
    for _ in range(8):
      crc = ((crc << 1) ^ polynomial if crc & (1 << (width - 1)) else crc << 1) & mask
    result.append(crc)
  return tuple(result)


def _crc24(data):
  crc = 0xfedcba
  table = _table(24, 0x5d6dcb)
  for byte in data:
    crc = ((crc << 8) ^ table[((crc >> 16) ^ byte) & 255]) & 0xffffff
  return crc


def _header_crc(data20):
  crc = 0x1a
  for shift in range(19, -1, -1):
    bit = ((crc >> 10) ^ (data20 >> shift)) & 1
    crc = ((crc << 1) & 0x7ff) ^ (0x385 if bit else 0)
  return crc


@dataclass
class _Observation:
  stamp: int | None = None
  cycle: int = -1
  data: bytes = b''
  values: tuple[bool, ...] | None = None
  reason: str = 'NOT_RECEIVED'

  def fresh(self, now):
    return self.values is not None and self.stamp is not None and 0 <= now - self.stamp < TIMEOUT_NS


class OemSteeringWarning:
  """Signals come from the runtime DBC; CRC/framing use the wire protocol."""
  def __init__(self, dbc_name='landrover_defender_2023'):
    self.message = DBC(dbc_name).name_to_msg[MESSAGE]
    self.signals = self.message.sigs
    self.address = self.message.address
    self.c2_raw_version = C2_RAW_VERSION if 'WARNING_C2_M96_RAW' in self.signals else 0
    self.epoch = 0
    self.reset()

  def reset(self, epoch=0):
    self.epoch = epoch
    self.observations = {1: _Observation(), 2: _Observation()}

  def _value(self, name, data):
    return int(self.signals[name].get_raw_value(data))

  def _crc_valid(self, flags, cycle, data):
    words = (self.message.size - 5) // 2
    header_crc = _header_crc(((flags & 3) << 18) | (self.address << 7) | words)
    header = bytes([(flags << 3) | (self.address >> 8), self.address & 255,
                    (words << 1) | (header_crc >> 10), (header_crc >> 2) & 255,
                    ((header_crc & 3) << 6) | cycle])
    return _crc24(header + data[2:-3]) == self._value('FRAME_CRC24_RAW', data)

  def receive(self, address, source, data, stamp, *, valid=True):
    if address != self.address or source != SOURCE:
      return False
    if type(stamp) is not int or stamp < self.epoch or stamp < 0:
      return False
    if len(data) != self.message.size:
      for observation in self.observations.values():
        if observation.stamp is None or stamp >= observation.stamp:
          observation.values, observation.reason = None, 'BAD_LENGTH'
      return False
    selector = self._value('CYCLE_MOD8', data)
    if selector not in self.observations:
      return False  # Other cycle classes are not warning clear requests.
    previous = self.observations[selector]
    if previous.stamp is not None and stamp < previous.stamp:
      return False
    flags, cycle = self._value('HEADER_FLAGS_RAW', data), self._value('CYCLE_COUNTER_RAW', data)
    reason = ('INVALID_EVENT' if not valid else 'BAD_METADATA' if flags > 31 or cycle > 63 else
              'BAD_CRC' if not self._crc_valid(flags, cycle, data) else
              'NULL_FRAME' if not self._value('HEADER_NFI_RAW', data) else '')
    if reason:
      previous.values, previous.reason = None, reason
      return False
    names = ('DRIVER_HANDLE_WARNING_REQUEST_RAW',) if selector == 1 else (
      'WARNING_C2_M94_RAW', 'WARNING_C2_M95_RAW', 'WARNING_C2_M97_RAW')
    if selector == 2 and self.c2_raw_version == C2_RAW_VERSION:
      names += ('WARNING_C2_M96_RAW',)
    values = tuple(bool(self._value(n, data)) for n in names)
    if cycle == previous.cycle and previous.stamp is not None and stamp - previous.stamp < TIMEOUT_NS:
      # Other fields in a CRC-valid frame may change without changing this
      # observation. Only contradictory warning values invalidate its state.
      if values != previous.values:
        previous.values, previous.reason = None, 'CONFLICTING_CYCLE'
      return False  # Duplicates never extend the observation's freshness.
    self.observations[selector] = _Observation(stamp, cycle, bytes(data), values, 'RECEIVED')
    return True

  def snapshot(self, now):
    c1, c2 = self.observations[1], self.observations[2]
    fresh1, fresh2 = c1.fresh(now), c2.fresh(now)
    reason = c1.reason if fresh1 or c1.values is None else 'RECEIVE_TIMEOUT'
    return {'version': VERSION, 'sourceEpoch': self.epoch, 'observedMonoTime': c1.stamp or 0,
            'valid': fresh1, 'requested': bool(c1.values and c1.values[0]),
            'c2ObservedMonoTime': c2.stamp or 0, 'c2Valid': fresh2,
            'c2M94': bool(c2.values and c2.values[0]), 'c2M95': bool(c2.values and c2.values[1]),
            'c2M97': bool(c2.values and c2.values[2]), 'reason': reason,
            'c2M96': bool(self.c2_raw_version and c2.values and c2.values[3]),
            'c2RawVersion': self.c2_raw_version,
            'cycle': max(0, c1.cycle), 'c2Cycle': max(0, c2.cycle), 'source': SOURCE}
