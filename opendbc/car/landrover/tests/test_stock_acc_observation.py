import pytest

from opendbc.car.landrover.stock_acc_observation import (
  StockAccObservation, TIMEOUT_NS, HUD, FRONT, PEDAL, BUTTON, RES_SEEN, GAS_SEEN,
)

EPOCH = 10_000_000_000
STEP = 20_000_000


def crc8(data, xor):
  crc = 0
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ (0x1d if crc & 128 else 0)) & 255
  return crc ^ xor


def set_raw(data, sig, value):
  bit = sig.start_bit
  for i in range(sig.size):
    shift = i if sig.is_little_endian else sig.size - 1 - i
    data[bit // 8] = (data[bit // 8] & ~(1 << (bit % 8))) | (((value >> shift) & 1) << (bit % 8))
    bit = bit + 1 if sig.is_little_endian else bit + 15 if bit % 8 == 0 else bit - 1


def packet(core, role, tick, values):
  (source, address), spec = next((k, v) for k, v in core.specs.items() if v[0] == role)
  _, m, fields, crc, counter, checksum, selector = spec
  data = bytearray(m.size)
  for name, value in zip(fields, values):
    set_raw(data, m.sigs[name], value)
  if counter is not None:
    n = (tick * (8 if role == 9 else 4) + selector) % 64 if selector is not None else tick % 16
    set_raw(data, counter, n)
  if crc == 'fr':
    set_raw(data, m.sigs['FLAGS_RAW'], 4)
    from opendbc.car.landrover.oem_warning import _header_crc
    flags, cyc = data[0], data[1]
    h = _header_crc((address << 7) | 13)
    head = bytes([(flags << 3) | (address >> 8), address & 255, 26 | (h >> 10), (h >> 2) & 255, ((h & 3) << 6) | cyc])
    crc24 = 0xfedcba
    for byte in head + data[2:-3]:
      crc24 ^= byte << 16
      for _ in range(8):
        crc24 = ((crc24 << 1) ^ (0x5d6dcb if crc24 & 0x800000 else 0)) & 0xffffff
    data[-3:] = crc24.to_bytes(3, 'big')
  elif crc:
    end, xor = (5, 0xcc) if crc == 'hud' else crc
    set_raw(data, checksum, crc8(data[1:end], xor))
  return address, bytes(data), source


def feed(core, tick, *, moving=False, gas=0, pedal=0, brake=0, button=0, active=True, override=False, skip=()):
  vals = [(1, 1 if override else 0, 1, 0, 6 if override else 3) if active else (0, 1, 0, 1, 6),
          (100, 100) if moving else (0, 0), (100, 100) if moving else (0, 0),
          (gas,), (pedal,), (brake,), (brake * 40,), (button,), (1, 0, 1, 1), (0, 0)]
  t = EPOCH + tick * STEP
  core.receive(t, [packet(core, r, tick, v) for r, v in enumerate(vals) if r not in skip])
  return core.snapshot(t)


def scenario(kind):
  core = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(core, i, moving=True)
  for i in range(5, 110):
    feed(core, i, button=4 if kind == 'res' and 25 <= i < 30 else 0,
         gas=int(kind == 'pedal' and i >= 95), pedal=20 if kind == 'pedal' and i >= 95 else 0)
  result = feed(core, 110, moving=True, gas=int(kind == 'pedal'), pedal=20 if kind == 'pedal' else 0)
  return core, result


@pytest.mark.parametrize('kind,expected', [('res', 'resHistory'), ('pedal', 'pedalHistory'), ('none', 'noObservedInput')])
def test_whole_stop_history_and_independent_current_state(kind, expected):
  core, s = scenario(kind)
  assert s['departureKind'] == expected and s['departureHistoryComplete']
  assert s['departureStartMonoTime'] == EPOCH + 5 * STEP
  assert s['departureEndMonoTime'] == EPOCH + 110 * STEP
  assert s['accState'] == 'active' and s['motionState'] == 'moving'
  if kind == 'res':
    assert s['departureResFirstMonoTime'] == EPOCH + 25 * STEP
    assert s['departureEndMonoTime'] - s['departureResLastMonoTime'] > 1_000_000_000
    assert s['departureInputMask'] == RES_SEEN
  if kind == 'pedal':
    assert s['departureInputMask'] == GAS_SEEN
  assert not any('permission' in k.lower() or 'controlsallowed' in k.lower() for k in s)


def test_initial_stopped_state_is_known_but_start_history_is_unknown():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(20):
    s = feed(c, i)
  assert s['accState'] == 'active' and s['motionState'] == 'stopped'
  assert not s['historyComplete'] and s['departureKind'] == 'none'
  assert feed(c, 20, moving=True)['departureKind'] == 'inputHistoryUnknown'


def test_res_request_does_not_predict_departure_or_reactivate_inactive_acc():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True)
  for i in range(5, 150):
    s = feed(c, i, active=False, button=4 if i == 20 else 0)
  assert s['accState'] == 'inactive' and s['motionState'] == 'stopped' and s['departureKind'] == 'none'
  assert s['historyInputMask'] & RES_SEEN
  assert feed(c, 150, moving=True, active=False)['departureKind'] == 'mixedContext'


def test_override_release_and_brake_are_independent_of_hud_acc_state():
  c = StockAccObservation(epoch=EPOCH)
  assert feed(c, 0, moving=True, gas=1, pedal=50, override=True)['accState'] == 'override'
  assert feed(c, 1, moving=True, active=False, gas=1, pedal=50)['accState'] == 'inactive'
  assert feed(c, 2, moving=True, active=False)['accState'] == 'inactive'
  s = feed(c, 3, moving=True, brake=1)
  assert s['accState'] == 'active' and s['brakeBinary']  # Observed before the later HUD transition.


def test_late_record_within_a_completed_stop_retracts_only_its_history_claim():
  c, s = scenario('none')
  c.receive(EPOCH + 50 * STEP, [packet(c, BUTTON, 50, (4,))], now=EPOCH + 111 * STEP)
  s = c.snapshot(EPOCH + 111 * STEP)
  assert s['departureKind'] == 'unknown' and not s['departureHistoryComplete']
  assert s['accState'] == 'active' and s['motionState'] == 'moving'


def test_duplicate_does_not_extend_freshness_and_conflict_is_unknown():
  c = StockAccObservation(epoch=EPOCH)
  p = packet(c, HUD, 0, (1, 0, 1, 0, 3))
  c.receive(EPOCH, [p])
  c.receive(EPOCH + STEP, [p])
  assert c.snapshot(EPOCH + TIMEOUT_NS)['accState'] == 'unknown'
  c.receive(EPOCH + TIMEOUT_NS + STEP, [packet(c, HUD, 1, (1, 0, 1, 0, 3))])
  c.receive(EPOCH + TIMEOUT_NS + STEP, [packet(c, HUD, 1, (0, 1, 0, 1, 6))])
  assert c.snapshot(EPOCH + TIMEOUT_NS + STEP)['accState'] == 'unknown'


def test_invalid_crc_and_capture_restart_do_not_erase_other_known_channels():
  c = StockAccObservation(epoch=EPOCH)
  feed(c, 0, moving=True)
  a, b, bus = packet(c, PEDAL, 1, (20,))
  c.receive(EPOCH + STEP, [(a, bytes([b[0] ^ 1]) + b[1:], bus)])
  s = c.snapshot(EPOCH + STEP)
  assert not s['validMask'] & (1 << PEDAL) and s['accState'] == 'active'
  c.invalidate_native()
  s = c.snapshot(EPOCH + STEP)
  assert s['accState'] == 'active' and s['motionState'] == 'moving'
  assert not s['validMask'] & (1 << BUTTON)


def test_single_axle_and_time_expiry_cannot_complete_departure():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True)
  for i in range(5, 20):
    feed(c, i)
  c.receive(EPOCH + 20 * STEP, [packet(c, FRONT, 20, (100, 100))])
  assert c.snapshot(EPOCH + 20 * STEP)['motionState'] == 'mixed'
  s = c.snapshot(EPOCH + 20 * STEP + TIMEOUT_NS)
  assert s['motionState'] == 'unknown' and s['departureKind'] == 'none'


@pytest.mark.parametrize('source,address', [(2, 507), (0, 50), (6, 50), (4, 49)])
def test_wrong_sources_or_can0_id_collision_are_ignored(source, address):
  c = StockAccObservation(epoch=EPOCH)
  c.receive(EPOCH, [(address, bytes(8), source)])
  assert c.snapshot(EPOCH)['validMask'] == 0


def test_private_layout_does_not_replace_operational_can_or_radar_definitions():
  from opendbc.can.dbc import DBC
  m = DBC('landrover_defender_2023').name_to_msg['PSCM_Out']
  assert m.address == 50 and m.size == 8


def test_endpoint_closure_does_not_use_future_button_as_a_past_cause():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True)
  for i in range(5, 50):
    feed(c, i)
  s = feed(c, 50, moving=True, skip=(BUTTON,))
  assert s['historyState'] == 'closing' and s['departureKind'] == 'none'
  c.receive(EPOCH + 51 * STEP, [packet(c, BUTTON, 51, (4,))])
  s = c.snapshot(EPOCH + 51 * STEP)
  assert s['departureKind'] == 'noObservedInput' and s['departureInputMask'] == 0
  assert s['buttonCode'] == 4 and s['classifiedMonoTime'] > s['departureEndMonoTime']


def test_delayed_in_interval_button_can_be_observed_before_endpoint_closure():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True)
  for i in range(5, 50):
    feed(c, i)
  feed(c, 50, moving=True, skip=(BUTTON,))
  stamp = EPOCH + 50 * STEP - STEP // 2
  c.receive(stamp, [packet(c, BUTTON, 50, (4,))], now=EPOCH + 50 * STEP)
  c.receive(EPOCH + 51 * STEP, [packet(c, BUTTON, 51, (0,))])
  s = c.snapshot(EPOCH + 51 * STEP)
  assert s['departureKind'] == 'resHistory' and s['departureResFirstMonoTime'] == stamp


def test_held_input_at_stop_start_preserves_receipt_time_and_is_not_a_new_edge():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True, button=4)
  s = feed(c, 5, skip=(BUTTON,))
  assert s['resFirstMonoTime'] == EPOCH + 4 * STEP
  assert s['resFirstMonoTime'] < s['historyStartMonoTime']
  assert s['historyInitialInputMask'] & RES_SEEN


def test_can_backlog_revokes_history_without_erasing_independent_native_receipts():
  c = StockAccObservation(epoch=EPOCH)
  feed(c, 0, moving=True)
  feed(c, 1)
  c.invalidate_can()
  s = c.snapshot(EPOCH + STEP)
  assert s['accState'] == 'unknown' and s['motionState'] == 'unknown'
  assert s['validMask'] & (1 << BUTTON) and not s['historyComplete']
  assert s['historyReason'] == 'CAN_BACKLOG'


def test_missing_endpoint_channel_keeps_known_res_but_never_claims_no_missing_input():
  c = StockAccObservation(epoch=EPOCH)
  for i in range(5):
    feed(c, i, moving=True)
  for i in range(5, 30):
    feed(c, i, button=4 if i == 10 else 0)
  feed(c, 30, moving=True, skip=(PEDAL,))
  s = c.snapshot(EPOCH + 30 * STEP + TIMEOUT_NS)
  assert s['departureKind'] == 'resHistoryPartial'
  assert not s['departureHistoryComplete'] and s['departureReason'] == 'ENDPOINT_NOT_BRACKETED'
