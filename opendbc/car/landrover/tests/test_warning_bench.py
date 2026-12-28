"""Offline envelopes, independent bitwise CRC and explicit field preservation."""
import random

import pytest
from opendbc.can.dbc import DBC
from opendbc.can.packer import set_value
from opendbc.car.landrover.warning_bench import (
  WarningBenchTrial, Mode, mode_catalog, FIELDS, HANDS, FRONT, CLEAR, COMMON,
  HANDS_KIND, FRONT_KIND, INNER_CRC, ICON2, ICON,
)
from opendbc.car.landrover.oem_warning import MESSAGE, TIMEOUT_NS
from opendbc.car.landrover.oem_warning_test import MAX_DURATION_NS


MSG = DBC('landrover_defender_2023').name_to_msg[MESSAGE]
S = MSG.sigs
BITS = {HANDS: 70, FRONT: 120, CLEAR: 94, COMMON: 95, FRONT_KIND: 96, HANDS_KIND: 97, ICON2: 62, ICON: 63}
EXPECTED = {
  Mode.HANDS_DISPLAY: (HANDS,), Mode.COMMON_ONLY: (COMMON,), Mode.HANDS_KIND: (HANDS_KIND,),
  Mode.COMMON_HANDS: (COMMON, HANDS_KIND), Mode.HANDS_FULL: (HANDS, COMMON, HANDS_KIND),
  Mode.FRONT_DISPLAY: (FRONT,), Mode.FRONT_KIND: (FRONT_KIND,),
  Mode.COMMON_FRONT: (COMMON, FRONT_KIND), Mode.FRONT_FULL: (FRONT, COMMON, FRONT_KIND),
  Mode.HANDS_END_WITH_M94: (HANDS, COMMON, HANDS_KIND),
  Mode.HANDS_END_WITHOUT_M94: (HANDS, COMMON, HANDS_KIND),
  Mode.CLEAR_ONLY: (CLEAR,),
  Mode.HUD_WARN_ICON2: (ICON2,),
  Mode.HUD_WARN_ICON: (ICON,),
}


def bitcrc(data, width, polynomial, initial):
  mask = (1 << width) - 1
  c = initial
  for b in data:
    c ^= b << (width - 8)
    for _ in range(8):
      c = ((c << 1) ^ polynomial if c & (1 << (width - 1)) else c << 1) & mask
  return c


def seal(data):
  cycle, flags = data[1], data[0]
  c = 0x1a
  val = ((flags & 3) << 18) | (0x31 << 7) | 13
  for i in range(19, -1, -1):
    b = ((c >> 10) ^ (val >> i)) & 1
    c = ((c << 1) & 0x7ff) ^ (0x385 if b else 0)
  h = bytes([(flags << 3), 0x31, 26 | (c >> 10), (c >> 2) & 255, ((c & 3) << 6) | cycle])
  data[-3:] = bitcrc(h + data[2:-3], 24, 0x5d6dcb, 0xfedcba).to_bytes(3, 'big')
  return bytes(data)


def frame(cycle=1, *, seed=17, values=None, valid_inner=True):
  data = bytearray(random.Random(seed).randbytes(31))
  data[0], data[1] = 4, cycle
  for name in FIELDS.get(cycle % 8, ()):
    set_value(data, S[name], 0)
  for name, value in (values or {}).items():
    set_value(data, S[name], value)
  if cycle % 8 == 2:
    data[10] = bitcrc(data[11:18], 8, 0x1d, 0) ^ 0x25
    if not valid_inner:
      data[10] ^= 1
  return seal(data)


def use(trial, data=None, now=101, *, received=None, epoch=0, **kw):
  return trial.envelope(MSG.address, 5, data if data is not None else frame(), now,
                        received_ns=now if received is None else received, source_epoch=epoch, **kw)


def armed(mode=Mode.HANDS_FULL):
  x = WarningBenchTrial(enable_fixture=True)
  assert x.start(mode, 100)
  return x


@pytest.mark.parametrize('mode', list(Mode))
@pytest.mark.parametrize('cycle', [1, 2, 9, 10, 57, 58])
def test_mode_fields_and_all_other_payload_bits_are_preserved(mode, cycle):
  x = armed(mode)
  original = frame(cycle, seed=cycle + 312)
  result = use(x, original)
  fields = FIELDS[cycle % 8]
  selected = [n for n in EXPECTED[mode] if n in fields]
  for name in fields:
    assert S[name].get_raw_value(result.derived) == int(name in selected)
    assert ((result.derived[BITS[name] // 8] >> (BITS[name] % 8)) & 1) == int(name in selected)
  mask = bytearray(31)
  for name in selected:
    mask[BITS[name] // 8] |= 1 << (BITS[name] % 8)
  if selected:
    mask[-3:] = b'\xff' * 3
    if cycle % 8 == 2:
      mask[10] = 255
  assert all(not (a ^ b) & ~m for a, b, m in zip(original, result.derived, mask))
  assert original[:2] == result.derived[:2]  # Header/cycle never rewritten.
  assert seal(bytearray(result.derived)) == result.derived
  if cycle % 8 == 2:
    assert bitcrc(result.derived[11:18], 8, 0x1d, 0) ^ 0x25 == result.derived[10]
  assert result.changed == bool(selected)
  assert result.original == original and result.source_epoch == result.trial_epoch == 0


def test_layout_and_catalog_do_not_claim_runtime_or_opcodes():
  assert set(EXPECTED) == set(Mode)
  for name, bit in BITS.items():
    assert (S[name].start_bit, S[name].size, S[name].is_little_endian) == (bit, 1, False)
  assert S[INNER_CRC].start_bit == 87
  for row in mode_catalog():
    assert row['runtime_available'] is False and row['firmware_opcode'] is None
    assert row['physical_output'] == 'UNVERIFIED'
  with pytest.raises(ValueError):
    armed('invented')


def test_default_disabled_restart_and_busy_requests_never_enable_or_extend():
  x = WarningBenchTrial()
  assert not x.start(Mode.HANDS_FULL, 100)
  assert not use(x).changed
  x = armed()
  until = x.deadline
  assert not x.start(Mode.FRONT_FULL, 101) and x.deadline == until and x.mode == Mode.HANDS_FULL
  assert not use(WarningBenchTrial(enable_fixture=True), now=102).changed
  with pytest.raises(ValueError):
    WarningBenchTrial(enable_fixture=1)


@pytest.mark.parametrize('mode', [Mode.HANDS_END_WITH_M94, Mode.HANDS_END_WITHOUT_M94])
def test_cleanup_is_three_distinct_normal_c2_observations_with_no_ttl_extension(mode):
  x = armed(mode)
  assert use(x, frame(1)).changed and use(x, frame(2), 102).changed
  deadline = x.deadline
  assert x.finish(110) and x.finish(111) and x.deadline == deadline
  assert not use(x, frame(9), 112).changed
  for i, cycle in enumerate([10, 18, 26]):
    data = frame(cycle)
    result = use(x, data, 120 + 10 * i)
    assert result.phase == 'CLEANUP' and result.changed
    assert S[CLEAR].get_raw_value(result.derived) == (mode == Mode.HANDS_END_WITH_M94)
    assert S[COMMON].get_raw_value(result.derived) == S[HANDS_KIND].get_raw_value(result.derived) == 1
    if i < 2:
      assert use(x, data, 121 + 10 * i).reason == 'DUPLICATE'
      assert x.cleanup_frames == i + 1
  assert x.reason == 'CLEANUP_COMPLETE' and x.deadline is None
  assert not use(x, frame(34), 151).changed


@pytest.mark.parametrize('name', list(BITS))
def test_natural_warning_immediately_cancels_without_clearing_original(name):
  x = armed()
  cl = 1 if name in FIELDS[1] else 2
  data = frame(cl, values={name: 1})
  r = use(x, data)
  assert not r.changed and r.derived == data and r.reason == 'ORIGINAL_WARNING_PRESENT'
  assert not use(x, frame(9 if cl == 1 else 10), 102).changed


@pytest.mark.parametrize('kind', ['short', 'frame_crc', 'inner_crc', 'null', 'flags', 'cycle',
                                  'invalid', 'stale', 'future', 'pre_start', 'epoch'])
def test_bad_inputs_abort_and_never_resume_by_recovery(kind):
  x = armed()
  body = frame(2)
  kw = {}
  if kind == 'short':
    body = body[:-1]
  elif kind == 'frame_crc':
    body = body[:-1] + bytes([body[-1] ^ 1])
  elif kind == 'inner_crc':
    body = frame(2, valid_inner=False)
  elif kind in ('null', 'flags', 'cycle'):
    b = bytearray(body)
    b[0 if kind != 'cycle' else 1] = {'null': 0, 'flags': 32, 'cycle': 66}[kind]
    body = bytes(b) if kind == 'flags' else seal(b)
  elif kind == 'invalid':
    kw['valid'] = False
  elif kind == 'stale':
    kw['received'] = 100
  elif kind == 'future':
    kw['received'] = 102
  elif kind == 'pre_start':
    kw['received'] = 99
  else:
    kw['epoch'] = 1
  now = 100 + TIMEOUT_NS if kind == 'stale' else 101
  r = use(x, body, now, **kw)
  assert not r.changed and r.derived == body and x.deadline is None
  assert not use(x, frame(10), now + 1).changed


def test_deadline_cleanup_expiry_cancel_clock_and_epoch_restart():
  x = armed(Mode.HANDS_END_WITH_M94)
  assert x.finish(101)
  r = use(x, frame(2), 100 + MAX_DURATION_NS)
  assert not r.changed and r.reason == 'EXPIRED'
  x = armed()
  x.cancel()
  assert not use(x).changed
  x = armed()
  assert not use(x, now=99).changed and x.reason == 'CLOCK_RESET'
  assert x.start(Mode.HANDS_DISPLAY, 200, source_epoch=200)
  assert use(x, now=201, epoch=0).reason == 'SOURCE_EPOCH_CHANGED'
  with pytest.raises(ValueError):
    x.start(Mode.HANDS_DISPLAY, 202, source_epoch=203)


def test_duplicates_reordering_conflicting_cycles_and_receive_gaps():
  for kind in ['duplicate', 'reorder', 'conflict', 'gap']:
    x = armed()
    body = frame(1)
    use(x, body, 110, received=110)
    if kind == 'duplicate':
      assert use(x, body, 120).reason == 'DUPLICATE'
      assert x.last_received[1][0] == 110
    elif kind == 'reorder':
      assert use(x, frame(9), 120, received=109).reason == 'OUT_OF_ORDER_RECEIPT'
    elif kind == 'conflict':
      assert use(x, frame(1, seed=2), 120).reason == 'CONFLICTING_CYCLE'
    else:
      assert use(x, frame(9), 110 + TIMEOUT_NS).reason == 'RECEIVE_GAP'


@pytest.mark.parametrize('source,address,cycle', [(6, MSG.address, 1), (4, MSG.address, 2),
                                                 (5, MSG.address + 1, 1), (5, MSG.address, 0)])
def test_other_streams_and_mux_classes_pass_through(source, address, cycle):
  x = armed()
  b = frame(cycle)
  r = x.envelope(address, source, b, 101, received_ns=101)
  assert not r.changed and r.derived == b and x.deadline is not None


def test_complete_copy_does_not_prove_cut_through_c2_checksum_is_available_early():
  # CRC8 arrives before its protected fields. Two model-valid inputs can have
  # the same received prefix yet require different early output checksums.
  # Synthetic framing counterexample only; no OEM semantic claim or RTL edit.
  a = frame(2)
  b = bytearray(a)
  set_value(b, S[COMMON], 1)
  for tail in range(256):
    b[17] = tail  # Uninterpreted protected data, not an approved vehicle value.
    if bitcrc(b[11:18], 8, 0x1d, 0) ^ 0x25 == a[10]:
      break
  else:
    pytest.fail('no synthetic equal-checksum prefix')
  b = seal(b)
  assert a[:11] == b[:11] and a != b
  x, y = armed(Mode.COMMON_ONLY), armed(Mode.COMMON_ONLY)
  first, second = use(x, a), use(y, b)
  assert first.changed and second.reason == 'ORIGINAL_WARNING_PRESENT' and not second.changed
  assert first.derived[10] != second.derived[10]
  assert seal(bytearray(first.derived)) == first.derived
  assert seal(bytearray(second.derived)) == second.derived


@pytest.mark.parametrize('previous,next_cycle', [(2, 18), (10, 2), (1, 17), (9, 1)])
def test_forward_gap_or_old_cycle_cannot_be_counted_as_a_normal_cleanup_observation(previous, next_cycle):
  x = armed(Mode.HANDS_END_WITH_M94)
  use(x, frame(previous), 101)
  assert x.finish(102)
  result = use(x, frame(next_cycle), 103)
  assert result.reason == 'NONCONSECUTIVE_CYCLE' and not result.changed and x.deadline is None


def test_same_host_batch_keeps_distinct_cycles_but_not_duplicate_draws():
  x = armed(Mode.HANDS_END_WITH_M94)
  use(x, frame(58), 101)
  x.finish(102)
  for cycle in (2, 10, 18):
    result = use(x, frame(cycle), 103)
    assert result.changed and result.phase == 'CLEANUP'
  assert x.reason == 'CLEANUP_COMPLETE'


def test_unchecked_or_failed_crc_is_not_reported_as_pass():
  disabled = use(WarningBenchTrial())
  assert disabled.outer_crc_verified is disabled.inner_crc_verified is None
  for cycle in (1, 2):
    checked = use(armed(), frame(cycle))
    assert checked.outer_crc_verified is True
    assert checked.inner_crc_verified is (True if cycle == 2 else None)
  bad = use(armed(), frame(2, valid_inner=False))
  assert bad.outer_crc_verified is True and bad.inner_crc_verified is False
  assert bad.reason == 'BAD_INNER_CRC' and not bad.changed
