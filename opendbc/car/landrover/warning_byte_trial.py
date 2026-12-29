"""PC-only single-byte semantics and C2 cache comparison; no transport or support.

Operations are semantic names, never allocated firmware opcodes. Complete-frame
checks below cannot be performed ahead of future data by a cut-through FPGA.
Cache snapshots are immutable test inputs, not a live receiver/lease authority.
"""
from dataclasses import dataclass

from opendbc.can.packer import set_value
from opendbc.car.landrover.warning_bench import WarningBenchTrial
from opendbc.car.landrover.warning_coordinate_trial import CoordinateTrial, layout, preset, validate_original, _signal_bits

# Existing FPGA MAX_AGE_CLOCKS=4,000,000 at 80MHz. Not the CAN command lease.
CACHE_TTL_NS = 50_000_000


def _payload_names(fixture):
  return sorted((n for n in fixture.sigs if n.startswith('PAYLOAD_BYTE_')), key=lambda n: fixture.sigs[n].start_bit)


@dataclass(frozen=True)
class ByteTrial:
  selector: int
  byte_name: str
  mask: int
  value: int
  operation: str

  def __post_init__(self):
    fixture, production = layout()
    names = _payload_names(fixture)
    if (type(self.selector) is not int or self.selector not in (1, 2) or self.byte_name not in names
        or type(self.mask) is not int or not 1 <= self.mask <= 255
        or type(self.value) is not int or not 0 <= self.value <= 255 or self.value & ~self.mask
        or self.operation not in ('OR', 'MASKED_SET')):
      raise ValueError('invalid_byte_trial')
    start = fixture.sigs[self.byte_name].start_bit
    for bit in range(8):
      if self.mask & (1 << bit):
        CoordinateTrial(self.selector, start + bit, 1, 'intel', 0)
    # FPGA wire-v1 preservation table, with positions obtained from named DBC fields.
    names = (('Hud_Warn_Icon2', 'Hud_Warn_Icon', 'WARNING_C1_M69_RAW', 'DRIVER_HANDLE_WARNING_REQUEST_RAW',
              'WARNING_C1_M120_RAW', 'WARNING_C1_M121_RAW', 'WARNING_C1_M160_RAW', 'WARNING_C1_M161_RAW',
              'WARNING_C1_M162_RAW', 'WARNING_C1_M164_RAW') if self.selector == 1
             else ('WARNING_C2_M94_RAW', 'WARNING_C2_M95_RAW', 'WARNING_C2_M96_RAW'))
    warning_bits = set()
    for name in names:
      warning_bits.update(_signal_bits(production.sigs[name] if name in production.sigs else fixture.sigs[name]))
    if self.operation == 'MASKED_SET' and any(start + bit in warning_bits and self.mask & (1 << bit)
                                             and not self.value & (1 << bit) for bit in range(8)):
      raise ValueError('native_warning_clear_forbidden')

  @classmethod
  def from_coordinate(cls, coordinate, operation='MASKED_SET'):
    if not isinstance(coordinate, CoordinateTrial):
      raise ValueError('coordinate_trial_required')
    patches = coordinate.plan()['bytePatches']
    if len(patches) != 1:
      raise ValueError('single_byte_required')
    name, mask, value = patches[0]
    return cls(coordinate.selector, name, mask, value, operation)

  def apply(self, basis):
    if type(basis) is not int or not 0 <= basis <= 255:
      raise ValueError('invalid_basis_byte')
    return basis | self.value if self.operation == 'OR' else (basis & ~self.mask) | self.value

  def plan(self):
    fixture, _ = layout()
    names = _payload_names(fixture)
    return dict(address=fixture.address, cycleMod8=self.selector, payloadIndex=names.index(self.byte_name),
                byteName=self.byte_name, mask=self.mask, value=self.value, operation=self.operation,
                canId=None, firmwareOpcode=None, runtimeAvailable=False)

  def preview(self, original):
    """Current-frame PC copy. This is deliberately NOT C2 cached replay."""
    validate_original(original, self.selector)
    fixture, _ = layout()
    data = bytearray(original)
    signal = fixture.sigs[self.byte_name]
    set_value(data, signal, self.apply(int(signal.get_raw_value(original))))
    if data != original:
      if self.selector == 2:
        set_value(data, fixture.sigs['C2_PDU_CRC_RAW'], WarningBenchTrial._inner_crc(data))
      set_value(data, fixture.sigs['FRAME_CRC24_RAW'], WarningBenchTrial()._frame_crc(data))
    return bytes(data)


def byte_preset(name):
  return ByteTrial.from_coordinate(preset(name), 'OR')


def _stamp(value):
  if type(value) is not int or value < 0:
    raise ValueError('nonnegative_integer_required')
  return value


@dataclass(frozen=True)
class C2CacheBasis:
  previous: bytes
  original: bytes
  previous_ns: int
  received_ns: int
  source_epoch: int
  generation: int

  def __post_init__(self):
    for value in (self.previous_ns, self.received_ns, self.source_epoch, self.generation):
      _stamp(value)
    if not 0 < self.received_ns - self.previous_ns < CACHE_TTL_NS:
      raise ValueError('cache_anchor_time_gap')
    for data in (self.previous, self.original):
      validate_original(data, 2, reject_warning=False)
    fixture, _ = layout()
    cycle, counter = (fixture.sigs[n] for n in ('CYCLE_COUNTER_RAW', 'C2_COUNTER_RAW'))
    if ((cycle.get_raw_value(self.original) - cycle.get_raw_value(self.previous)) % 64 != 8
        or (counter.get_raw_value(self.original) - counter.get_raw_value(self.previous)) % 16 != 2):
      raise ValueError('cache_counter_not_locked')

  def prepare(self, trial, *, now_ns, cycle, token, request_generation):
    """Prepare from two complete normal anchors; later originals must invalidate it."""
    for value in (now_ns, cycle, token, request_generation):
      _stamp(value)
    fixture, _ = layout()
    if (not isinstance(trial, ByteTrial) or trial.selector != 2 or cycle > 63 or token > 255
        or cycle != (fixture.sigs['CYCLE_COUNTER_RAW'].get_raw_value(self.original) + 8) % 64):
      raise ValueError('invalid_cache_request')
    pdu_start = min(_signal_bits(fixture.sigs['C2_COUNTER_RAW'])) // 8
    if not pdu_start <= fixture.sigs[trial.byte_name].start_bit // 8 < pdu_start + 7:
      raise ValueError('cached_pdu_request_required')
    if not self.received_ns <= now_ns < self.received_ns + CACHE_TTL_NS:
      raise ValueError('cache_expired')
    validate_original(self.original, 2)  # Known warnings in the basis take priority.
    derived = bytearray(self.original)
    set_value(derived, fixture.sigs['CYCLE_COUNTER_RAW'], cycle)
    signal = fixture.sigs[trial.byte_name]
    set_value(derived, signal, trial.apply(int(signal.get_raw_value(derived))))
    counter = fixture.sigs['C2_COUNTER_RAW']
    set_value(derived, counter, (int(counter.get_raw_value(self.original)) + 2) % 16)
    set_value(derived, fixture.sigs['C2_PDU_CRC_RAW'], WarningBenchTrial._inner_crc(derived))
    return PreparedC2(trial, bytes(derived), self.original, self.received_ns, now_ns, self.source_epoch,
                      self.generation, request_generation, token, cycle)


@dataclass(frozen=True)
class PreparedC2:
  trial: ByteTrial
  prepared: bytes
  cache_original: bytes
  cache_received_ns: int
  prepared_ns: int
  source_epoch: int
  cache_generation: int
  request_generation: int
  token: int
  cycle: int

  def usable(self, *, now_ns, source_epoch, cache_generation, request_generation, token, cycle, trial):
    values = (now_ns, source_epoch, cache_generation, request_generation, token, cycle)
    return (all(type(v) is int and v >= 0 for v in values)
            and trial == self.trial and self.prepared_ns <= now_ns < self.cache_received_ns + CACHE_TTL_NS
            and (source_epoch, cache_generation, request_generation, token, cycle) ==
                (self.source_epoch, self.cache_generation, self.request_generation, self.token, self.cycle))

  def offline_compare(self, current, **context):
    """Complete-frame comparison, not runtime authorization or wire transmission."""
    if not self.usable(**context):
      raise ValueError('prepared_context_changed_or_expired')
    validate_original(current, 2)
    fixture, _ = layout()
    if fixture.sigs['CYCLE_COUNTER_RAW'].get_raw_value(current) != self.cycle:
      raise ValueError('header_cycle_mismatch')
    if fixture.sigs['C2_COUNTER_RAW'].get_raw_value(current) != fixture.sigs['C2_COUNTER_RAW'].get_raw_value(self.prepared):
      raise ValueError('counter_prediction_mismatch')
    # Explicit raw byte fields keep vehicle/PDU coordinates in the private DBC.
    crc_bits = _signal_bits(fixture.sigs['C2_PDU_CRC_RAW'])
    counter_bits = _signal_bits(fixture.sigs['C2_COUNTER_RAW'])
    pdu_start = min(counter_bits) // 8
    pdu_end = pdu_start + 7  # Existing seven-byte inner CRC domain.
    data = bytearray(current)
    for name, signal in fixture.sigs.items():
      if name.startswith('PAYLOAD_BYTE_'):
        index = signal.start_bit // 8
        basis = self.prepared if pdu_start <= index < pdu_end or index == min(crc_bits) // 8 else current
        set_value(data, signal, int(signal.get_raw_value(basis)))
    set_value(data, fixture.sigs['FRAME_CRC24_RAW'], WarningBenchTrial()._frame_crc(data))
    return dict(currentOriginal=current, cacheOriginal=self.cache_original, effective=bytes(data),
                cacheReceivedNs=self.cache_received_ns, cacheAgeNs=context['now_ns'] - self.cache_received_ns,
                preparedNs=self.prepared_ns, sourceEpoch=self.source_epoch, cacheGeneration=self.cache_generation,
                requestGeneration=self.request_generation, token=self.token, cycle=self.cycle,
                predictedCounter=int(fixture.sigs['C2_COUNTER_RAW'].get_raw_value(self.prepared)),
                basis='CACHED_PDU', runtimeAvailable=False)
