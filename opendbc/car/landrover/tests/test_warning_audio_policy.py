"""Desired sound policy is a PC contract, never a new firmware identity."""
import pytest

from opendbc.car.landrover.warning_runtime import AUTOMATIC_RULES, Sound, WarningRule, WarningProposal, desired_rule


def evaluate(p, now, event='driverDistracted2', **kw):
  rule = AUTOMATIC_RULES[event]
  args = dict(source_epoch=1, observed_ns=now, valid_until_ns=now + 1_500_000_000,
              present=frozenset((event,)), selected_type=event + '/' + rule.alert_type, valid=True, onroad=True)
  args.update(kw)
  return p.evaluate(now, **args)


def proposal():
  return WarningProposal(low_pulse_ns=2_000_000_000, repeat_bound_ns=2_000_000_000,
                         rules=AUTOMATIC_RULES, repeat_interval_ns=2_000_000_000)


@pytest.mark.parametrize('event, sound', [
  ('belowSteerSpeed', Sound.A_ONCE), ('driverDistracted1', Sound.A_ONCE), ('sleepWarning', Sound.A_ONCE),
  ('driverUnresponsive1', Sound.NONE), ('driverDistracted2', Sound.A_LONG), ('driverDistracted3', Sound.A_LONG),
  ('driverUnresponsive2', Sound.A_LONG), ('driverUnresponsive3', Sound.A_LONG), ('steerSaturated', Sound.A_LONG),
  ('fcw', Sound.B_LONG),
])
def test_selected_explicit_event_rule(event, sound):
  rule = AUTOMATIC_RULES[event]
  assert desired_rule(event + '/' + rule.alert_type) == rule
  intent = evaluate(proposal(), 10, event)
  assert intent.sound == sound
  assert intent.display == ('M120' if event == 'fcw' else 'M70')
  assert desired_rule('manualRestart/warning') is None
  assert desired_rule(event + '/wrongType') is None


def test_two_second_requests_have_distinct_attempts_no_heartbeat_or_catchup_replay():
  p = proposal()
  first = evaluate(p, 10)
  assert p.begin_sound(first.sound_event, 10)
  for now in (11, 1_000_000_010, 1_999_999_999):
    intent = evaluate(p, now)
    assert intent.sound_event == first.sound_event and not intent.start_sound
  second = evaluate(p, 2_000_000_010)
  assert second.start_sound and second.sound_event == first.sound_event + 1
  assert p.begin_sound(second.sound_event, 2_000_000_010)
  # A delayed call creates just one present request, no backlog of missed sounds.
  late = evaluate(p, 8_000_000_010)
  assert late.sound_event == second.sound_event + 1
  assert late.sound_deadline_ns == 10_000_000_010


@pytest.mark.parametrize('event', ['belowSteerSpeed', 'sleepWarning', 'driverDistracted1', 'driverUnresponsive1'])
def test_single_or_silent_never_retriggers_while_held(event):
  p = proposal()
  first = evaluate(p, 10, event)
  if first.start_sound:
    assert p.begin_sound(first.sound_event, 10)
  for now in (2_000_000_010, 20_000_000_010):
    intent = evaluate(p, now, event)
    assert intent is None or (intent.sound == Sound.NONE and not intent.start_sound)


@pytest.mark.parametrize('failure', ['stale', 'epoch', 'offroad'])
def test_no_replay_after_restart_or_missing_input_until_event_really_clears(failure):
  p = proposal()
  first = evaluate(p, 10)
  assert p.begin_sound(first.sound_event, 10)
  kwargs = {'valid': False} if failure == 'stale' else {'source_epoch': 2} if failure == 'epoch' else {'onroad': False}
  assert evaluate(p, 100, **kwargs) is None
  epoch = 2 if failure == 'epoch' else 1
  assert evaluate(p, 200, source_epoch=epoch) is None
  assert evaluate(p, 300, source_epoch=epoch, present=frozenset(), selected_type='') is None
  assert evaluate(p, 400, source_epoch=epoch).start_sound


def test_priority_clear_does_not_queue_hidden_or_cleared_repeat():
  p = proposal()
  first = evaluate(p, 10)
  assert p.begin_sound(first.sound_event, 10)
  assert evaluate(p, 2_100_000_000, selected_type='fcw/permanent') is None
  assert evaluate(p, 3_000_000_000, present=frozenset(), selected_type='') is None
  assert p.selected_sound_event is None


def test_short_b_is_representable_without_assigning_it_to_live_fcw_or_a_wire_value():
  # A PC-only profile test. The production FCW policy remains B_LONG.
  rules = {'fcw': WarningRule(Sound.B_SHORT, display='M120')}
  p = WarningProposal(low_pulse_ns=2_000_000_000, repeat_bound_ns=2_000_000_000, rules=rules)
  first = evaluate(p, 10, 'fcw')
  assert first.sound == Sound.B_SHORT and first.start_sound
  assert p.begin_sound(first.sound_event, 10)
  held = evaluate(p, 2_000_000_010, 'fcw')
  assert held.sound == Sound.NONE and not held.start_sound
  assert AUTOMATIC_RULES['fcw'].sound == Sound.B_LONG
