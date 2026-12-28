"""Offline envelope-copy experiments. No transport or vehicle runtime imports.

Mode names are PC fixture identifiers, NOT FPGA opcodes or firmware support.
The caller's fixture opt-in does not prove physical isolation. Original vehicle
warnings always pass through; this module never clears their fields.
"""
from dataclasses import dataclass

from opendbc.can.dbc import DBC
from opendbc.can.packer import set_value
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.oem_warning import MESSAGE, TIMEOUT_NS, _crc24, _header_crc
from opendbc.car.landrover.oem_warning_test import MAX_DURATION_NS
from opendbc.car.landrover.warning_test_modes import Mode

HANDS = 'DRIVER_HANDLE_WARNING_REQUEST_RAW'
FRONT = 'WARNING_C1_M120_RAW'
CLEAR = 'WARNING_C2_M94_RAW'
COMMON = 'WARNING_C2_M95_RAW'
FRONT_KIND = 'WARNING_C2_M96_RAW'
HANDS_KIND = 'WARNING_C2_M97_RAW'
ICON2 = 'Hud_Warn_Icon2'
ICON = 'Hud_Warn_Icon'
INNER_CRC = 'WARNING_C2_PDU_CRC_RAW'
FIELDS = {1: (HANDS, FRONT, ICON2, ICON), 2: (CLEAR, COMMON, FRONT_KIND, HANDS_KIND)}


# Immutable selected fields; no numeric ID/bit/scale duplication.
_SELECTIONS = {
  Mode.HANDS_DISPLAY: (HANDS,),
  Mode.COMMON_ONLY: (COMMON,),
  Mode.HANDS_KIND: (HANDS_KIND,),
  Mode.COMMON_HANDS: (COMMON, HANDS_KIND),
  Mode.HANDS_FULL: (HANDS, COMMON, HANDS_KIND),
  Mode.FRONT_DISPLAY: (FRONT,),
  Mode.FRONT_KIND: (FRONT_KIND,),
  Mode.COMMON_FRONT: (COMMON, FRONT_KIND),
  Mode.FRONT_FULL: (FRONT, COMMON, FRONT_KIND),
  Mode.HANDS_END_WITH_M94: (HANDS, COMMON, HANDS_KIND),
  Mode.HANDS_END_WITHOUT_M94: (HANDS, COMMON, HANDS_KIND),
  Mode.CLEAR_ONLY: (CLEAR,),
  Mode.HUD_WARN_ICON2: (ICON2,),
  Mode.HUD_WARN_ICON: (ICON,),
}


def mode_catalog():
  return tuple({'mode': mode.value, 'fields': _SELECTIONS[mode],
                'runtime_available': False, 'firmware_opcode': None,
                'physical_output': 'UNVERIFIED'} for mode in Mode)


@dataclass(frozen=True)
class EnvelopeCopy:
  original: bytes
  derived: bytes
  reason: str
  mode: str | None
  phase: str
  source_epoch: int | None
  trial_epoch: int
  received_ns: int | None
  evaluated_ns: int
  cycle: int | None = None
  before: tuple[tuple[str, int], ...] = ()
  after: tuple[tuple[str, int], ...] = ()
  outer_crc_verified: bool | None = None
  inner_crc_verified: bool | None = None

  @property
  def changed(self):
    return self.original != self.derived


class WarningBenchTrial:
  """Bounded PC-only state; explicit start, no sender and no background work."""
  def __init__(self, *, enable_fixture=False, dbc_name='landrover_defender_2023'):
    if type(enable_fixture) is not bool:
      raise ValueError('explicit_fixture_opt_in')
    self.enabled = enable_fixture
    self.message = DBC(dbc_name).name_to_msg[MESSAGE]
    self.signals = self.message.sigs
    if self.message.size != 31:
      raise ValueError('unsupported_framing_length')
    for name in (HANDS, FRONT, CLEAR, COMMON, FRONT_KIND, HANDS_KIND, ICON2, ICON):
      sig = self.signals[name]
      if (sig.size, sig.factor, sig.offset, sig.is_signed) != (1, 1, 0, False):
        raise ValueError('incompatible_named_field')
      if not 2 <= sig.msb // 8 < self.message.size - 3:
        raise ValueError('field_outside_payload')
      if name in FIELDS[2] and not 11 <= sig.msb // 8 < 18:
        raise ValueError('field_outside_inner_crc_domain')
    for name, size in ((INNER_CRC, 8), ('FRAME_CRC24_RAW', 24)):
      if self.signals[name].size != size:
        raise ValueError('incompatible_named_checksum')
    self.mode = None
    self.phase = 'IDLE'
    self.deadline = None
    self.epoch = 0
    self.last_now = None
    self.last_received = {}
    self.cleanup_frames = 0
    self.reason = 'IDLE'

  def cancel(self, reason='CANCELLED'):
    self.deadline = None
    self.phase = 'IDLE'
    self.reason = reason
    self.last_received.clear()

  def _clock(self, now):
    if type(now) is not int or now < 0:
      self.cancel('BAD_TIME')
      raise ValueError('non_negative_monotonic_time')
    if self.last_now is not None and now < self.last_now:
      self.last_now = now
      self.cancel('CLOCK_RESET')
      return False
    self.last_now = now
    if self.deadline is not None and now >= self.deadline:
      self.cancel('EXPIRED')
    return True

  def start(self, mode, now_ns, *, source_epoch=0):
    chosen = Mode(mode)  # Reject unknown modes, without enabling any firmware.
    if not self._clock(now_ns):
      return False
    if type(source_epoch) is not int or not 0 <= source_epoch <= now_ns:
      self.cancel('BAD_EPOCH')
      raise ValueError('explicit_source_epoch')
    if not self.enabled or self.deadline is not None:
      return False
    self.mode, self.epoch = chosen, source_epoch
    self.deadline = now_ns + MAX_DURATION_NS
    self.phase, self.reason = 'ACTIVE', 'FIXTURE_ACTIVE'
    self.last_received.clear()
    self.cleanup_frames = 0
    self.started_ns = now_ns
    return True

  def finish(self, now_ns):
    if not self._clock(now_ns) or self.deadline is None:
      return False
    if self.mode not in (Mode.HANDS_END_WITH_M94, Mode.HANDS_END_WITHOUT_M94):
      self.cancel('FINISHED')
      return True
    # No restart/extension of the absolute deadline and no duplicate tail queue.
    if self.phase == 'ACTIVE':
      self.phase, self.reason = 'CLEANUP', 'FIXTURE_CLEANUP'
    return True

  def _value(self, name, data):
    return int(self.signals[name].get_raw_value(data))

  def _frame_crc(self, data):
    flags = self._value('HEADER_FLAGS_RAW', data)
    cycle = self._value('CYCLE_COUNTER_RAW', data)
    words = (self.message.size - 5) // 2
    h = _header_crc(((flags & 3) << 18) | (self.message.address << 7) | words)
    header = bytes([(flags << 3) | (self.message.address >> 8), self.message.address & 255,
                    (words << 1) | (h >> 10), (h >> 2) & 255, ((h & 3) << 6) | cycle])
    return _crc24(header + data[2:-3])

  @staticmethod
  def _inner_crc(data):
    # Existing C2 framing/checksum model, not a duplicate vehicle signal map.
    return defender_crc(data[11:18]) ^ 0xcc ^ 0x25

  def envelope(self, address, source, data, now_ns, *, received_ns=None, source_epoch=0, valid=True):
    if not isinstance(data, bytes):
      raise ValueError('immutable_envelope_bytes')
    outer_ok = inner_ok = None
    def result(reason, derived=data, cycle=None, before=(), after=()):
      return EnvelopeCopy(data, derived, reason, self.mode.value if self.mode else None,
                          self.phase, source_epoch if type(source_epoch) is int else None, self.epoch,
                          received_ns, now_ns, cycle, before, after, outer_ok, inner_ok)
    def abort(reason):
      self.cancel(reason)
      return result(reason)
    if not self._clock(now_ns):
      return result('CLOCK_RESET')
    if self.deadline is None:
      return result(self.reason if self.reason != 'IDLE' else 'PASSTHROUGH')
    if address != self.message.address or source != 5:
      return result('OTHER_SOURCE_OR_ADDRESS')
    if type(source_epoch) is not int or source_epoch != self.epoch:
      return abort('SOURCE_EPOCH_CHANGED')
    if (type(received_ns) is not int or not self.started_ns <= received_ns <= now_ns or
        now_ns - received_ns >= TIMEOUT_NS):
      return abort('INVALID_OR_STALE_RECEIPT')
    if type(valid) is not bool or not valid:
      return abort('INVALID_EVENT')
    if len(data) != self.message.size:
      return abort('BAD_LENGTH')
    cycle = self._value('CYCLE_COUNTER_RAW', data)
    selector = self._value('CYCLE_MOD8', data)
    flags = self._value('HEADER_FLAGS_RAW', data)
    if flags > 31 or cycle > 63:
      return abort('BAD_METADATA')
    if selector not in FIELDS:
      return result('OTHER_CLASS', cycle=cycle)
    if not self._value('HEADER_NFI_RAW', data):
      return abort('NULL_FRAME')
    outer_ok = self._frame_crc(data) == self._value('FRAME_CRC24_RAW', data)
    if not outer_ok:
      return abort('BAD_FRAME_CRC')
    if selector == 2:
      inner_ok = self._inner_crc(data) == self._value(INNER_CRC, data)
      if not inner_ok:
        return abort('BAD_INNER_CRC')
    previous = self.last_received.get(selector)
    if previous:
      stamp, old_cycle, old_data = previous
      if received_ns < stamp:
        return abort('OUT_OF_ORDER_RECEIPT')
      if received_ns - stamp >= TIMEOUT_NS:
        return abort('RECEIVE_GAP')
      if cycle == old_cycle:
        if data != old_data:
          return abort('CONFLICTING_CYCLE')
        return result('DUPLICATE', cycle=cycle)
      if (cycle - old_cycle) % 64 != 8:
        return abort('NONCONSECUTIVE_CYCLE')
    before = tuple((name, self._value(name, data)) for name in FIELDS[selector])
    if any(value for _, value in before):
      return abort('ORIGINAL_WARNING_PRESENT')
    self.last_received[selector] = (received_ns, cycle, data)
    selected = _SELECTIONS[self.mode]
    if self.phase == 'CLEANUP':
      selected = ((CLEAR, COMMON, HANDS_KIND) if self.mode == Mode.HANDS_END_WITH_M94
                  else (COMMON, HANDS_KIND))
    derived = bytearray(data)
    for name in FIELDS[selector]:
      if name in selected:
        set_value(derived, self.signals[name], 1)  # OR only; originals were checked.
    changed = bytes(derived) != data
    if changed:
      if selector == 2:
        set_value(derived, self.signals[INNER_CRC], self._inner_crc(derived))
      set_value(derived, self.signals['FRAME_CRC24_RAW'], self._frame_crc(derived))
    after = tuple((name, self._value(name, derived)) for name in FIELDS[selector])
    out = result('FIXTURE_COPY' if changed else 'UNSELECTED_CLASS', bytes(derived), cycle, before, after)
    if self.phase == 'CLEANUP' and selector == 2:
      self.cleanup_frames += 1
      if self.cleanup_frames == 3:
        self.cancel('CLEANUP_COMPLETE')
    return out
