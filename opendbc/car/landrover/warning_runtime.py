"""Semantic warning proposal, without wire encoding or runtime registration.

Timing arguments are caller-supplied PC inputs until FPGA timing is agreed.
An intent is not evidence of a cluster display or completed chime. Original
comma alerts/audio remain owned by selfdrived; this module cannot change them.
"""
from dataclasses import dataclass
from enum import Enum


class Sound(str, Enum):
  NONE = 'none'
  A_ONCE = 'a_once'
  A_THREE = 'a_three'
  A_REPEAT_BOUNDED = 'a_repeat_bounded'


LOW_SPEED = 'belowSteerSpeed'
STAGES = {
  'driverDistracted1': Sound.A_ONCE,
  'driverDistracted2': Sound.A_THREE,
  'driverDistracted3': Sound.A_REPEAT_BOUNDED,
  'driverUnresponsive1': Sound.NONE,
  'driverUnresponsive2': Sound.A_THREE,
  'driverUnresponsive3': Sound.A_REPEAT_BOUNDED,
}


def runtime_supported(firmware):
  from opendbc.car.landrover.warning_runtime_can import supported
  return supported(firmware)


@dataclass(frozen=True)
class WarningIntent:
  event: str
  episode: int
  sound_event: int
  sound: Sound
  display: str
  deadline_ns: int
  sound_deadline_ns: int
  start_sound: bool = False


class WarningProposal:
  """Bounded state for paired PC tests; no Params, threads, or sender.

  `present` is the complete, fresh event-name set, not just the selected alert.
  Thus hiding a warning behind a higher-priority alert does not rearm its sound.
  A downstream receiver must consume sound_event once; heartbeat repeats are
  not additional chimes. That receiver is not implemented by this proposal.
  """
  def __init__(self, *, low_pulse_ns, repeat_bound_ns):
    if any(type(n) is not int or n <= 0 for n in (low_pulse_ns, repeat_bound_ns)):
      raise ValueError('explicit_positive_PC_timing_required')
    self.low_pulse_ns, self.repeat_bound_ns = low_pulse_ns, repeat_bound_ns
    self.epoch = None
    self.last_now = None
    self.last_stamp = None
    self.present = frozenset()
    self.consumed = {}
    self.serial = 0
    self.episode = 0
    self.reason = 'IDLE'
    self.blocked = False
    self.signature = None
    self.last_source_stamps = None
    self.attempted = set()
    self.selected_sound_event = None
    self.selected_until = 0

  def begin_sound(self, sound_event, now_ns):
    """Consume before attempting output; uncertainty never authorizes a retry.

    This is a PC boundary, not a firmware/ECU completion acknowledgement.
    One profile (including a three-chime profile) has one attempt identity.
    """
    if (type(sound_event) is not int or type(now_ns) is not int or self.last_now is None
        or now_ns < self.last_now or now_ns >= self.selected_until
        or sound_event != self.selected_sound_event or sound_event in self.attempted):
      return False
    self.attempted.add(sound_event)
    return True

  def evaluate(self, now_ns, *, source_epoch, observed_ns, valid_until_ns,
               present, selected_type, valid=False, onroad=False, source_stamps=None):
    self.selected_sound_event, self.selected_until = None, 0
    if type(now_ns) is not int or now_ns < 0:
      self.blocked, self.reason = True, 'BAD_TIME'
      return None
    clock_reset = self.last_now is not None and now_ns < self.last_now
    self.last_now = now_ns
    if (clock_reset or type(source_epoch) is not int or source_epoch < 0 or valid is not True or onroad is not True
        or type(observed_ns) is not int or type(valid_until_ns) is not int
        or not 0 <= observed_ns <= now_ns < valid_until_ns
        or not isinstance(present, frozenset) or len(present) > 64
        or any(not isinstance(n, str) or len(n) > 96 for n in present)
        or not isinstance(selected_type, str) or len(selected_type) > 128):
      self.blocked, self.reason = True, 'INVALID_OR_STALE'
      return None
    restart = self.epoch is not None and source_epoch != self.epoch
    stamps = (observed_ns, observed_ns) if source_stamps is None else source_stamps
    if (type(stamps) is not tuple or len(stamps) != 2
        or any(type(t) is not int or not 0 <= t <= observed_ns for t in stamps)
        or max(stamps) != observed_ns):
      self.blocked, self.reason = True, 'INVALID_SOURCE_STAMPS'
      return None
    signature = (present, selected_type, valid_until_ns)
    if not restart and stamps == self.last_source_stamps and signature != self.signature:
      self.blocked, self.reason = True, 'CONFLICTING_OBSERVATION'
      return None
    if (not restart and self.last_source_stamps is not None
        and any(new < old for new, old in zip(stamps, self.last_source_stamps, strict=True))):
      self.blocked, self.reason = True, 'OLD_OBSERVATION'
      return None
    if restart or self.blocked:
      # Recovery never interprets a still-present warning as a new episode.
      self.consumed = {name: None for name in present if name == LOW_SPEED or name in STAGES}
      self.present = present
      self.blocked = False
    self.epoch, self.last_stamp = source_epoch, observed_ns
    self.last_source_stamps = stamps
    self.signature = signature
    for name in tuple(self.consumed):
      if name not in present:
        del self.consumed[name]
    self.attempted.intersection_update(v.sound_event for v in self.consumed.values() if v is not None)
    if not self.present.intersection(STAGES) and present.intersection(STAGES):
      self.episode += 1
    self.present = present
    parts = selected_type.split('/')
    name = parts[0]
    if (len(parts) != 2 or name not in present
        or (name == LOW_SPEED and parts[1] != 'warning')
        or (name in STAGES and parts[1] != 'permanent')
        or (name != LOW_SPEED and name not in STAGES)):
      self.reason = 'NOT_SELECTED_ALLOWLIST'
      return None
    if name not in self.consumed:
      self.serial += 1
      sound = Sound.A_ONCE if name == LOW_SPEED else STAGES[name]
      if name == LOW_SPEED:
        self.episode += 1
      bound = self.low_pulse_ns if name == LOW_SPEED else self.repeat_bound_ns
      self.consumed[name] = WarningIntent(name, self.episode, self.serial, sound, 'M70', now_ns + bound,
                                          now_ns + bound)
    intent = self.consumed[name]
    if intent is None or (name == LOW_SPEED and now_ns >= intent.deadline_ns):
      self.reason = 'CONSUMED_UNTIL_CLEAR'
      return None
    self.reason = 'PROPOSAL_ONLY'
    # DM display follows current valid evidence, independently of bounded sound.
    # The low-speed pulse alone ends both additional display and sound.
    display_until = min(intent.deadline_ns, valid_until_ns) if name == LOW_SPEED else valid_until_ns
    sound_until = min(intent.sound_deadline_ns, valid_until_ns)
    sound = intent.sound if now_ns < sound_until else Sound.NONE
    start_sound = sound != Sound.NONE and intent.sound_event not in self.attempted
    if start_sound:
      self.selected_sound_event, self.selected_until = intent.sound_event, sound_until
    return WarningIntent(intent.event, intent.episode, intent.sound_event, sound,
                         intent.display, display_until, intent.sound_deadline_ns, start_sound)
