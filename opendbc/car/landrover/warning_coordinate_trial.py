"""PC-only 0x31 class1/2 raw-field plans; no sender, opcode or firmware permission.

Coordinates use the DBC flags+cycle envelope. Unknown payload bits are allowed;
known checksum/counter/framing bits are immutable targets. Actual raw-field
meaning and complete ECU checksum coverage are not established by this helper.
"""
from dataclasses import dataclass
from functools import cache
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.can.packer import set_value
from opendbc.car.landrover.oem_warning import MESSAGE
from opendbc.car.landrover.warning_bench import WarningBenchTrial


@cache
def layout():
  fixture = DBC(str(Path(__file__).with_suffix('.dbc'))).name_to_msg['FR31_COORDINATE_FIXTURE']
  production = DBC('landrover_defender_2023').name_to_msg[MESSAGE]
  if fixture.address != production.address or fixture.size != production.size:
    raise ValueError('coordinate_envelope_mismatch')
  for name in ('HEADER_FLAGS_RAW', 'CYCLE_COUNTER_RAW', 'CYCLE_MOD8', 'FRAME_CRC24_RAW'):
    a, b = fixture.sigs[name], production.sigs[name]
    if (a.start_bit, a.size, a.is_little_endian) != (b.start_bit, b.size, b.is_little_endian):
      raise ValueError('coordinate_framing_mismatch')
  return fixture, production


def _bits(start, size, little):
  out = []
  bit = start
  for _ in range(size):
    out.append(bit)
    bit = bit + 1 if little else (bit - 1 if bit % 8 else bit + 15)
  return tuple(out)


def _signal_bits(signal):
  return _bits(signal.start_bit, signal.size, signal.is_little_endian)


def validate_original(original, selector, *, reject_warning=True):
  """Complete PC input validation, not a cut-through header-time guarantee."""
  fixture, production = layout()
  if not isinstance(original, bytes) or len(original) != fixture.size:
    raise ValueError('invalid_coordinate_envelope')
  get = lambda name: int(fixture.sigs[name].get_raw_value(original))
  if (get('CYCLE_COUNTER_RAW') > 63 or get('HEADER_FLAGS_RAW') > 31 or not get('HEADER_NFI_RAW')
      or get('CYCLE_MOD8') != selector):
    raise ValueError('wrong_class_or_metadata')
  crc = WarningBenchTrial()
  if crc._frame_crc(original) != get('FRAME_CRC24_RAW'):
    raise ValueError('invalid_original_crc24')
  if selector == 2 and crc._inner_crc(original) != get('C2_PDU_CRC_RAW'):
    raise ValueError('invalid_original_pdu_crc')
  warning_names = (('WARNING_C1_M69_RAW', 'DRIVER_HANDLE_WARNING_REQUEST_RAW', 'WARNING_C1_M120_RAW') if selector == 1
                   else ('WARNING_C2_M95_RAW', 'WARNING_C2_M96_RAW', 'WARNING_C2_M97_RAW'))
  if reject_warning and any(production.sigs[name].get_raw_value(original) for name in warning_names):
    raise ValueError('original_warning_present')


@dataclass(frozen=True)
class CoordinateTrial:
  selector: int
  start_bit: int
  size: int
  byte_order: str
  value: int

  def __post_init__(self):
    if (type(self.selector) is not int or self.selector not in (1, 2)
        or type(self.start_bit) is not int or self.start_bit < 0
        or type(self.size) is not int or not 1 <= self.size <= 208
        or self.byte_order not in ('motorola', 'intel')
        or type(self.value) is not int or not 0 <= self.value < (1 << self.size)):
      raise ValueError('invalid_coordinate_trial')
    fixture, _ = layout()
    raw = [s for n, s in fixture.sigs.items() if n.startswith('PAYLOAD_BYTE_')]
    available = set().union(*map(_signal_bits, raw))
    if self.selector == 2:
      for name in ('C2_PDU_CRC_RAW', 'C2_COUNTER_RAW'):
        available.difference_update(_signal_bits(fixture.sigs[name]))
    if not set(self.positions) <= available:
      raise ValueError('protected_or_outside_payload')

  @property
  def positions(self):
    return _bits(self.start_bit, self.size, self.byte_order == 'intel')

  def plan(self):
    fixture, _ = layout()
    masks = {}
    for i, bit in enumerate(self.positions):
      mask, value = masks.get(bit // 8, (0, 0))
      shift = i if self.byte_order == 'intel' else self.size - 1 - i
      masks[bit // 8] = mask | (1 << (bit % 8)), value | (((self.value >> shift) & 1) << (bit % 8))
    byte_names = {s.start_bit // 8: n for n, s in fixture.sigs.items() if n.startswith('PAYLOAD_BYTE_')}
    return dict(address=fixture.address, cycleMod8=self.selector, startBit=self.start_bit, length=self.size,
                byteOrder=self.byte_order, rawValue=hex(self.value),
                bytePatches=tuple((byte_names[b], m, v) for b, (m, v) in sorted(masks.items())),
                firmwareOpcode=None, runtimeAvailable=False)

  def preview(self, original):
    """Immutable PC copy only, reusing existing CRC functions. No runtime output."""
    validate_original(original, self.selector)
    fixture, _ = layout()
    get = lambda name: int(fixture.sigs[name].get_raw_value(original))
    crc = WarningBenchTrial()
    derived = bytearray(original)
    for name, mask, value in self.plan()['bytePatches']:
      set_value(derived, fixture.sigs[name], (get(name) & ~mask) | value)
    if derived != original:
      if self.selector == 2:
        set_value(derived, fixture.sigs['C2_PDU_CRC_RAW'], crc._inner_crc(derived))
      set_value(derived, fixture.sigs['FRAME_CRC24_RAW'], crc._frame_crc(derived))
    return bytes(derived)


@cache
def preset(name):
  _, production = layout()
  signal_name = {'WarnDriverHandleBoth': 'WARNING_C1_M69_RAW', 'WarnningDriverHandle': 'DRIVER_HANDLE_WARNING_REQUEST_RAW'}[name]
  signal = production.sigs[signal_name]
  return CoordinateTrial(1, signal.start_bit, signal.size, 'intel' if signal.is_little_endian else 'motorola', 1)
