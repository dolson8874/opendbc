"""Single-byte semantics and complete-frame cache comparisons, never hardware TX."""
from dataclasses import FrozenInstanceError, replace

import pytest

from opendbc.car.landrover.warning_byte_trial import ByteTrial, C2CacheBasis, CACHE_TTL_NS, byte_preset
from opendbc.car.landrover.warning_coordinate_trial import CoordinateTrial
from opendbc.car.landrover.tests.test_warning_coordinate_trial import original_frame
from opendbc.car.landrover.tests.test_warning_bench import bitcrc, seal


@pytest.mark.parametrize('operation', ['OR', 'MASKED_SET'])
@pytest.mark.parametrize('mask', [1, 2, 0x20, 0x40, 0x60, 0x55, 0xff])
@pytest.mark.parametrize('basis', range(0, 256, 17))
def test_operations_preserve_every_unselected_bit(operation, mask, basis):
  value = 0x65 & mask
  trial = ByteTrial(1, 'PAYLOAD_BYTE_06', mask, value, operation)
  actual = trial.apply(basis)
  assert actual == (basis | value if operation == 'OR' else (basis & ~mask) | value)
  assert (actual ^ basis) & ~mask == 0
  if operation == 'OR':
    assert actual & basis == basis
  plan = trial.plan()
  assert (plan['payloadIndex'], plan['operation']) == (6, operation)
  assert plan['canId'] is plan['firmwareOpcode'] is None and not plan['runtimeAvailable']


@pytest.mark.parametrize('selector', [1, 2])
@pytest.mark.parametrize('index', range(26))
def test_single_byte_payload_coverage_and_protected_submask(selector, index):
  if selector == 2 and index in (8, 9):
    with pytest.raises(ValueError):
      ByteTrial(selector, f'PAYLOAD_BYTE_{index:02}', 255, 0, 'MASKED_SET')
    return
  trial = ByteTrial(selector, f'PAYLOAD_BYTE_{index:02}', 255, 0xff, 'MASKED_SET')
  original = original_frame(selector)
  derived = trial.preview(original)
  assert derived[2 + index] == 0xff and derived[:2] == original[:2]
  assert seal(bytearray(derived)) == derived
  if selector == 2:
    assert derived[10] == bitcrc(derived[11:18], 8, 0x1d, 0) ^ 0x25


@pytest.mark.parametrize('operation', ['OR', 'MASKED_SET'])
def test_partial_counter_byte_protects_low_nibble_for_both_operations(operation):
  for mask in range(1, 256):
    if mask & 15:
      with pytest.raises(ValueError):
        ByteTrial(2, 'PAYLOAD_BYTE_09', mask, mask, operation)
    else:
      trial = ByteTrial(2, 'PAYLOAD_BYTE_09', mask, mask, operation)
      assert trial.apply(0x0d) & 15 == 13


@pytest.mark.parametrize('args', [(True, 'PAYLOAD_BYTE_06', 32, 32, 'OR'), (3, 'PAYLOAD_BYTE_06', 32, 32, 'OR'),
 (1, 'FRAME_CRC24_RAW', 1, 1, 'OR'), (1, 'PAYLOAD_BYTE_26', 1, 1, 'OR'),
 (1, 'PAYLOAD_BYTE_06', 0, 0, 'OR'), (1, 'PAYLOAD_BYTE_06', True, 1, 'OR'),
 (1, 'PAYLOAD_BYTE_06', 32, True, 'OR'), (1, 'PAYLOAD_BYTE_06', 32, 1, 'OR'),
 (1, 'PAYLOAD_BYTE_06', 256, 0, 'OR'), (1, 'PAYLOAD_BYTE_06', 32, -1, 'OR'),
 (1, 'PAYLOAD_BYTE_06', 32, 32, 'SET'), (1, 'PAYLOAD_BYTE_06', 32, 32, 'XOR')])
def test_invalid_requests_are_rejected(args):
  with pytest.raises(ValueError):
    ByteTrial(*args)


def test_presets_use_or_and_never_silently_split_coordinates():
  for name, mask in [('WarnDriverHandleBoth', 0x20), ('WarnningDriverHandle', 0x40)]:
    trial = byte_preset(name)
    assert (trial.mask, trial.value, trial.operation) == (mask, mask, 'OR')
    assert trial.apply(0x80) == 0x80 | mask
  broad = CoordinateTrial(1, 69, 8, 'intel', 0x5a)
  assert len(broad.plan()['bytePatches']) == 2  # PC multi-byte analysis remains available.
  with pytest.raises(ValueError, match='single_byte'):
    ByteTrial.from_coordinate(broad)
  assert ByteTrial.from_coordinate(CoordinateTrial(2, 92, 4, 'intel', 15)).mask == 0xf0


def normal(cycle, counter, *, unselected=0x10, warning=False):
  data = bytearray(original_frame(2))
  data[1], data[11], data[13], data[14] = cycle, counter, 0x80, unselected
  if warning:
    data[12] |= 2  # Independent raw M97 vector.
  data[10] = bitcrc(data[11:18], 8, 0x1d, 0) ^ 0x25
  return seal(data)


def prepared():
  basis = C2CacheBasis(normal(2, 14), normal(10, 0), 1_000_000, 11_000_000, 7, 9)
  trial = ByteTrial(2, 'PAYLOAD_BYTE_11', 0x20, 0x20, 'OR')
  snapshot = basis.prepare(trial, now_ns=12_000_000, cycle=18, token=4, request_generation=5)
  context = dict(now_ns=13_000_000, source_epoch=7, cache_generation=9, request_generation=5, token=4, cycle=18, trial=trial)
  return basis, trial, snapshot, context


def test_cached_replay_and_current_copy_are_different_and_keep_provenance():
  basis, trial, snapshot, context = prepared()
  current = normal(18, 2, unselected=0x80)
  row = snapshot.offline_compare(current, **context)
  derived = row['effective']
  assert current[14] == 0x80 and trial.preview(current)[14] == 0x80
  assert derived[14] == basis.original[14] == 0x10
  assert derived[13] == 0xa0 and derived[11] & 15 == 2
  assert row['currentOriginal'] == current and row['cacheOriginal'] == basis.original
  assert (row['cacheAgeNs'], row['predictedCounter'], row['basis']) == (2_000_000, 2, 'CACHED_PDU')
  assert not row['runtimeAvailable']
  assert derived[10] == bitcrc(derived[11:18], 8, 0x1d, 0) ^ 0x25
  assert seal(bytearray(derived)) == derived
  for i in [0, 1, *range(2, 10), *range(18, 28)]:
    assert derived[i] == current[i]
  with pytest.raises(FrozenInstanceError):
    snapshot.token = 5


@pytest.mark.parametrize('changes', [dict(source_epoch=8), dict(cache_generation=10), dict(request_generation=6), dict(token=5),
 dict(cycle=26), dict(now_ns=11_999_999), dict(now_ns=61_000_000), dict(now_ns=211_000_000), dict(now_ns=True),
 dict(trial=ByteTrial(2, 'PAYLOAD_BYTE_11', 0x20, 0, 'MASKED_SET'))])
def test_changed_context_or_expiry_rejects_prepared_crc_even_with_same_token(changes):
  _, _, snapshot, context = prepared()
  context.update(changes)
  assert not snapshot.usable(**context)
  with pytest.raises(ValueError, match='prepared_context'):
    snapshot.offline_compare(normal(18, 2), **context)


def test_exact_cache_ttl_and_prepare_does_not_renew_cache_age():
  basis, trial, _, context = prepared()
  snapshot = basis.prepare(trial, now_ns=60_999_999, cycle=18, token=4, request_generation=5)
  assert snapshot.usable(**(context | dict(now_ns=60_999_999)))
  assert not snapshot.usable(**(context | dict(now_ns=61_000_000)))
  for now in (11_000_000 + CACHE_TTL_NS, 211_000_000):
    with pytest.raises(ValueError, match='cache_expired'):
      basis.prepare(trial, now_ns=now, cycle=18, token=4, request_generation=5)


@pytest.mark.parametrize('first_cycle,second_cycle,first_counter,second_counter', [(50,58,12,14),(58,2,14,0),(2,10,0,2)])
def test_cycle_counter_wrap_and_high_counter_bits_remain_protected(first_cycle,second_cycle,first_counter,second_counter):
  basis = C2CacheBasis(normal(first_cycle,first_counter), normal(second_cycle,second_counter), 1, 2, 0, 0)
  trial = ByteTrial(2, 'PAYLOAD_BYTE_09', 0xf0, 0xe0, 'MASKED_SET')
  out = basis.prepare(trial, now_ns=3, cycle=(second_cycle+8)%64, token=0, request_generation=0)
  assert out.prepared[11] == 0xe0 | ((second_counter + 2) % 16)


@pytest.mark.parametrize('changes', [dict(previous_ns=11_000_000), dict(received_ns=51_000_000), dict(source_epoch=True),
 dict(original=normal(2,14)), dict(original=normal(10,1)), dict(original=normal(18,0)),
 dict(original=normal(10,0)[:-1]), dict(original=normal(10,0)[:-1]+b'\x00')])
def test_bad_anchor_lock_metadata_crc_or_length_never_prepares(changes):
  basis, _, _, _ = prepared()
  with pytest.raises(ValueError):
    replace(basis, **changes)


def test_preparation_scope_and_current_warning_or_corruption_take_priority():
  basis, trial, snapshot, context = prepared()
  with pytest.raises(ValueError, match='cached_pdu'):
    basis.prepare(ByteTrial(2, 'PAYLOAD_BYTE_16', 1, 1, 'OR'), now_ns=12_000_000, cycle=18, token=4, request_generation=5)
  for data in (normal(18,2,warning=True), normal(18,2)[:-1], normal(18,2)[:-1]+b'\x00'):
    with pytest.raises(ValueError):
      snapshot.offline_compare(data, **context)
  warning_basis = replace(basis, original=normal(10,0,warning=True))
  with pytest.raises(ValueError, match='warning_present'):
    warning_basis.prepare(trial, now_ns=12_000_000, cycle=18, token=4, request_generation=5)
  with pytest.raises(ValueError, match='header_cycle'):
    snapshot.offline_compare(normal(26,4), **context)
  with pytest.raises(ValueError, match='prediction_mismatch'):
    snapshot.offline_compare(normal(18,3), **context)


def test_two_new_normal_anchors_are_required_after_prediction_mismatch():
  with pytest.raises(ValueError, match='not_locked'):
    C2CacheBasis(normal(10,0), normal(18,3), 1, 2, 7, 10)
  basis = C2CacheBasis(normal(18,3), normal(26,5), 2, 3, 7, 11)
  trial = ByteTrial(2, 'PAYLOAD_BYTE_11', 1, 1, 'OR')
  snapshot = basis.prepare(trial, now_ns=4, cycle=34, token=8, request_generation=9)
  assert snapshot.prepared[11] & 15 == 7
