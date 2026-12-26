"""Read-only stock ACC observations. No control, sender, or permission API."""
from dataclasses import dataclass, field
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.oem_warning import _header_crc, _crc24
from opendbc.car.landrover.values import CanBus

VERSION = 1
TIMEOUT_NS = 200_000_000  # Host observation budget, not an OEM permission deadline.
AXLE_SKEW_NS = 50_000_000
HUD, FRONT, REAR, GAS, PEDAL, BRAKE, BRAKE_RAW, BUTTON, BCM, PROMPT = range(10)
REQUIRED = tuple(range(8))
GAS_SEEN, BRAKE_SEEN, RES_SEEN, CANCEL_SEEN, OTHER_SEEN = (1, 2, 4, 8, 16)


@dataclass
class Observation:
  stamp: int | None = None
  values: tuple | None = None
  counter: int | None = None
  reason: str = 'NOT_RECEIVED'

  def fresh(self, now):
    return self.values is not None and self.stamp is not None and 0 <= now - self.stamp < TIMEOUT_NS


@dataclass
class StopHistory:
  start: int
  complete: bool
  end: int = 0
  flags: int = 0
  res_first: int = 0
  res_last: int = 0
  gas_first: int = 0
  cancel_first: int = 0
  context_changed: bool = False
  initial_flags: int = 0
  reason: str = ''
  bridged: set = field(default_factory=set)


class StockAccObservation:
  def __init__(self, dbc_name='landrover_defender_2023', epoch=0):
    layout = DBC(dbc_name)
    private = DBC(str(Path(__file__).with_name('stock_acc_flexray_observation.dbc')))
    # CRC byte regions are protocol framing, while all signals/IDs use DBC names.
    self.specs = {}
    for role, name, names, crc in (
      (HUD, 'CRUISE_HUD_FLEXRAY_TO_OP', ('CRUISE_ON', 'CRUISE_OFF', 'GREEN', 'GRAY', 'MODE_RAW'), 'hud'),
      (FRONT, 'WheelSpeedFront', ('SpeedLeft', 'SpeedRight'), (6, 0x85)),
      (REAR, 'WheelSpeedRear', ('SpeedLeft', 'SpeedRight'), (6, 0x62)),
      (GAS, 'GasPedal_ON', ('GasPedalDriver',), None),
      (PEDAL, 'GasPedal', ('GasPedalPos',), (3, 0x12)),
      (BRAKE, 'StopAndGo', ('BrakeDriver',), (5, 0xde)),
      (BRAKE_RAW, 'Info02', ('BrakePedalPos',), (6, 0xd8)),
    ):
      message = layout.name_to_msg[name]
      source = CanBus.CAN2FLEXRAY if role == HUD else CanBus.UNDERBODY
      counter = next((s for n, s in message.sigs.items() if n.lower() in ('counter', 'rolling_counter')), None)
      checksum = next((s for n, s in message.sigs.items() if n.lower() in ('checksum', 'check_sum', 'crc')), None)
      self.specs[source, message.address] = (role, message, names, crc, counter, checksum, None)
    for role, name, names, source, selector in (
      (BUTTON, 'BCM_SWITCH_REQUEST_CANDIDATE', ('SWITCH_REQUEST_CODE_RAW',), 4, 1),
      (BCM, 'BCM_CRUISE_STATE_CANDIDATES', ('CRUISE_STATE_M164_RAW', 'OVERRIDE_RELATED_M170_RAW',
                                         'CRUISE_STATE_M171_RAW', 'CRUISE_STATE_M174_RAW'), 4, 0),
      (PROMPT, 'HUD_RESTART_OBSERVATION', ('HUD_MSG_M160_RAW', 'HUD_MSG_M162_RAW'), 6, 1),
    ):
      message = private.name_to_msg[name]
      self.specs[source, message.address] = (role, message, names, 'fr', message.sigs['CYCLE_COUNTER_RAW'], None, selector)
    self.epoch = epoch
    self.observations = [Observation() for _ in range(10)]
    self.history = self.pending = self.last_departure = None
    self.previous_motion = 'unknown'
    self.last_event_ns = epoch
    self.departure_kind, self.departure_reason = 'none', ''
    self.classified_at = 0
    self.transitions = self.invalid = self.late = self.duplicates = self.sequence_gaps = 0

  @property
  def native_addresses(self):
    return frozenset(k for k in self.specs if k[0] in (4, 6))

  def _break_history(self, reason, stamp=None):
    for h in (self.history, self.pending, self.last_departure if stamp is not None else None):
      if h is not None and (stamp is None or h.start <= stamp <= (h.end or stamp)):
        h.complete, h.reason = False, reason
        if h is self.last_departure:
          self.departure_kind, self.departure_reason = 'unknown', reason
    self.transitions += 1

  def invalidate_native(self, reason='CAPTURE_RESTART'):
    for role in (BUTTON, BCM, PROMPT):
      self.observations[role] = Observation(reason=reason)
    self._break_history(reason)

  def invalidate_can(self, reason='CAN_BACKLOG'):
    for role in (HUD, FRONT, REAR, GAS, PEDAL, BRAKE, BRAKE_RAW):
      self.observations[role] = Observation(reason=reason)
    self._break_history(reason)

  def _decode(self, spec, data, valid):
    role, m, names, crc, counter, checksum, selector = spec
    if len(data) != m.size:
      return None, None, 'BAD_LENGTH'
    if selector is not None and m.sigs['CYCLE_CLASS'].get_raw_value(data) != selector:
      return None, None, 'OTHER_CLASS'
    if not valid:
      return None, None, 'INVALID_EVENT'
    if crc == 'fr':
      flags = m.sigs['FLAGS_RAW'].get_raw_value(data)
      cycle = m.sigs['CYCLE_COUNTER_RAW'].get_raw_value(data)
      if flags > 31 or cycle > 63 or not m.sigs['HEADER_NFI_RAW'].get_raw_value(data):
        return None, None, 'NULL_OR_BAD_METADATA'
      words = (len(data) - 5) // 2
      hc = _header_crc(((flags & 3) << 18) | (m.address << 7) | words)
      header = bytes([(flags << 3) | (m.address >> 8), m.address & 255, (words << 1) | (hc >> 10),
                      (hc >> 2) & 255, ((hc & 3) << 6) | cycle])
      if _crc24(header + data[2:-3]) != int.from_bytes(data[-3:], 'big'):
        return None, None, 'BAD_CRC'
    elif crc:
      end, xor = (5, 0xcc) if crc == 'hud' else crc
      if (defender_crc(data[1:end]) ^ 0xcc ^ xor) != checksum.get_raw_value(data):
        return None, None, 'BAD_CRC'
    return tuple(int(m.sigs[n].get_raw_value(data)) for n in names), int(counter.get_raw_value(data)) if counter else None, ''

  def _history_input(self, role, stamp, values, *, initial=False):
    for h in (self.history, self.pending):
      if h is None or (initial and h is not self.history) or (stamp < h.start and not initial):
        continue
      if h.end and stamp >= h.end and role in REQUIRED:
        h.bridged.add(role)
      if h.end and stamp > h.end:
        continue  # Later actions cannot become earlier restart causes.
      if role in (GAS, PEDAL) and values[0]:
        h.flags |= GAS_SEEN
        h.gas_first = h.gas_first or stamp
      elif role in (BRAKE, BRAKE_RAW) and values[0]:
        h.flags |= BRAKE_SEEN
      elif role == BUTTON and values[0]:
        code = values[0]
        h.flags |= RES_SEEN if code == 4 else CANCEL_SEEN if code == 3 else OTHER_SEEN
        if code == 4:
          h.res_first, h.res_last = h.res_first or stamp, stamp
        if code == 3:
          h.cancel_first = h.cancel_first or stamp
      elif role == HUD and self.acc_state(values) == 'inactive':
        h.context_changed = True
      if initial:
        h.initial_flags = h.flags

  def receive(self, stamp, frames, *, now=None, valid=True):
    now = stamp if now is None else now
    if type(stamp) is not int or stamp < self.epoch or stamp > now:
      self.late += 1
      return
    changed = False
    for address, data, source in frames:
      spec = self.specs.get((source, address))
      if spec is None:
        continue
      role = spec[0]
      old = self.observations[role]
      values, counter, reason = self._decode(spec, data, valid)
      if reason == 'OTHER_CLASS':
        continue
      if old.stamp is not None and stamp < old.stamp:
        self.late += 1
        self._break_history('OUT_OF_ORDER', stamp)
        continue
      if now - stamp >= TIMEOUT_NS:
        reason = 'RECEIVE_TIMEOUT'
      if reason:
        self.invalid += 1
        self.observations[role] = Observation(stamp, None, counter, reason)
        if role in REQUIRED:
          self._break_history(reason, stamp)
        continue
      same_counter = counter is not None and counter == old.counter and old.fresh(stamp)
      if old.stamp == stamp or same_counter:
        if values != old.values:
          self.observations[role] = Observation(stamp, None, counter, 'CONFLICTING_OBSERVATION')
          if role in REQUIRED:
            self._break_history('CONFLICTING_OBSERVATION', stamp)
        else:
          self.duplicates += 1
        continue
      if old.stamp is None or stamp - old.stamp >= TIMEOUT_NS:
        if role in REQUIRED:
          self._break_history('INPUT_GAP', stamp)
      if counter is not None and old.counter is not None:
        width = 64 if spec[3] == 'fr' else 16
        step = 8 if role == PROMPT else 4 if role in (BUTTON, BCM) else 1
        self.sequence_gaps += (counter - old.counter) % width != step
      self.observations[role] = Observation(stamp, values, counter, 'RECEIVED')
      self._history_input(role, stamp, values)
      changed = True
    if changed:
      self.last_event_ns = max(self.last_event_ns, stamp)
      self.tick(now)

  @staticmethod
  def acc_state(v):
    if v in ((1, 0, 1, 0, 3), (1, 1, 1, 0, 6)):
      return 'override' if v[1] else 'active'
    return 'inactive' if v in ((0, 1, 0, 0, 0), (0, 1, 0, 1, 0), (0, 1, 0, 1, 6)) else 'unknown'

  def motion(self, now):
    a, b = self.observations[FRONT], self.observations[REAR]
    if not a.fresh(now) or not b.fresh(now) or abs(a.stamp - b.stamp) > AXLE_SKEW_NS:
      return 'unknown'
    values = a.values + b.values
    return 'stopped' if not any(values) else 'moving' if min(values) > 0 else 'mixed'

  def _finish(self, now):
    h = self.pending
    if h is None:
      return
    if not all(role in h.bridged for role in REQUIRED) and now - h.end < TIMEOUT_NS:
      return
    if not all(role in h.bridged for role in REQUIRED):
      h.complete, h.reason = False, 'ENDPOINT_NOT_BRACKETED'
    kind = ('mixedContext' if h.context_changed or h.flags & CANCEL_SEEN else
            'multipleInputs' if h.flags & GAS_SEEN and h.flags & RES_SEEN else 'pedalHistory' if h.flags & GAS_SEEN else
            'resHistory' if h.flags & RES_SEEN else 'otherInput' if h.flags & (BRAKE_SEEN | OTHER_SEEN) else 'noObservedInput')
    if not h.complete:
      kind = kind + 'Partial' if h.flags else 'inputHistoryUnknown'
    self.last_departure, self.pending = h, None
    self.departure_kind, self.departure_reason, self.classified_at = kind, h.reason, now
    self.transitions += 1

  def tick(self, now):
    current = self.motion(now)
    if self.history is not None:
      for role in REQUIRED:
        if self.history.complete and not self.observations[role].fresh(now):
          self.history.complete, self.history.reason = False, 'INPUT_GAP'
    if current == 'stopped' and self.history is None:
      start = max(self.observations[FRONT].stamp, self.observations[REAR].stamp)
      complete = self.previous_motion in ('moving', 'mixed') and all(self.observations[r].fresh(start) for r in REQUIRED)
      self.history = StopHistory(start, complete, reason='' if complete else 'STOP_START_UNKNOWN')
      for role in REQUIRED:
        o = self.observations[role]
        if o.fresh(start):
          self._history_input(role, o.stamp, o.values, initial=True)
      self.transitions += 1
    elif current == 'moving' and self.history is not None:
      if self.pending is not None:
        self.pending.complete, self.pending.reason = False, 'HISTORY_OVERLAP'
        self._finish(now + TIMEOUT_NS)
      self.history.end = max(self.observations[FRONT].stamp, self.observations[REAR].stamp)
      self.pending, self.history = self.history, None
      self.pending.bridged = {r for r in REQUIRED if self.observations[r].stamp is not None and self.observations[r].stamp >= self.pending.end}
      self.transitions += 1
    self.previous_motion = current
    self._finish(now)

  def snapshot(self, now):
    self.tick(now)
    obs = self.observations
    mask = sum(1 << r for r, o in enumerate(obs) if o.fresh(now))
    def v(role, size):
      return list(obs[role].values) if mask & (1 << role) else [0] * size
    h = self.history or self.pending or self.last_departure
    last = self.last_departure
    return {'version': VERSION, 'sourceEpoch': self.epoch, 'snapshotMonoTime': now, 'observedMonoTime': self.last_event_ns,
            'validMask': mask, 'inputMonoTimes': [o.stamp or 0 for o in obs], 'hudTuple': v(HUD, 5),
            'wheelRaw': v(FRONT, 2) + v(REAR, 2), 'gasBinary': v(GAS, 1)[0], 'pedalRaw': v(PEDAL, 1)[0],
            'brakeBinary': bool(v(BRAKE, 1)[0]), 'brakeRaw': v(BRAKE_RAW, 1)[0], 'buttonCode': v(BUTTON, 1)[0],
            'bcmRaw': v(BCM, 4), 'restartPromptRaw': v(PROMPT, 2),
            'accState': self.acc_state(obs[HUD].values) if mask & (1 << HUD) else 'unknown', 'motionState': self.motion(now),
            'historyState': 'tracking' if self.history else 'closing' if self.pending else 'completed' if h else 'none',
            'historyStartMonoTime': h.start if h else 0, 'historyEndMonoTime': h.end if h else 0,
            'historyComplete': bool(h and h.complete), 'historyInputMask': h.flags if h else 0,
            'resFirstMonoTime': h.res_first if h else 0, 'resLastMonoTime': h.res_last if h else 0,
            'gasFirstMonoTime': h.gas_first if h else 0, 'cancelFirstMonoTime': h.cancel_first if h else 0,
            'departureKind': self.departure_kind, 'departureReason': self.departure_reason,
            'classifiedMonoTime': self.classified_at, 'transitionCount': self.transitions,
            'invalidFrames': self.invalid, 'lateFrames': self.late, 'duplicateFrames': self.duplicates,
            'sequenceGaps': self.sequence_gaps, 'historyReason': h.reason if h else 'NO_STOP_HISTORY',
            'departureStartMonoTime': last.start if last else 0, 'departureEndMonoTime': last.end if last else 0,
            'departureInputMask': last.flags if last else 0, 'departureHistoryComplete': bool(last and last.complete),
            'departureResFirstMonoTime': last.res_first if last else 0, 'departureResLastMonoTime': last.res_last if last else 0,
            'historyInitialInputMask': h.initial_flags if h else 0, 'departureInitialInputMask': last.initial_flags if last else 0}
