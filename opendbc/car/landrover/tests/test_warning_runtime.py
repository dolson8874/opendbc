"""Semantic policy only; PC timings are not accepted firmware/vehicle timing."""
import pytest

from opendbc.car.landrover.warning_runtime import LOW_SPEED, STAGES, Sound, WarningProposal, runtime_supported


def policy():
  return WarningProposal(low_pulse_ns=50, repeat_bound_ns=100)


def evaluate(p, now, event=LOW_SPEED, **kwargs):
  args = dict(source_epoch=1, observed_ns=now, valid_until_ns=now + 1000,
              present=frozenset((event,)), selected_type=event + ('/warning' if event == LOW_SPEED else '/permanent'),
              valid=True, onroad=True)
  args.update(kwargs)
  return p.evaluate(now, **args)


def test_low_speed_pulses_once_then_no_display_or_sound_until_genuine_clear():
  p = policy()
  initial = evaluate(p, 10)
  assert initial.sound == Sound.A_ONCE and initial.display == 'M70'
  assert initial.deadline_ns == 60
  for now in range(11, 60):
    assert evaluate(p, now) == initial
  for now in (60, 61, 1000):
    assert evaluate(p, now) is None
  assert p.reason == 'CONSUMED_UNTIL_CLEAR'
  assert evaluate(p, 1001, present=frozenset(), selected_type='') is None
  assert evaluate(p, 1002).sound_event != initial.sound_event


@pytest.mark.parametrize('event,sound', STAGES.items())
def test_explicit_dm_stages_keep_audio_identity_and_absolute_bound(event, sound):
  p = policy()
  first = evaluate(p, 10, event)
  assert first.sound == sound
  assert evaluate(p, 11, event).sound_event == first.sound_event
  assert evaluate(p, 100, event).sound_deadline_ns == 110
  held = evaluate(p, 110, event)
  assert held.display == 'M70' and held.deadline_ns == 1110
  assert held.sound == Sound.NONE and not held.start_sound


def test_higher_alert_mask_and_units_changes_do_not_repeat_sound():
  p = policy()
  first = evaluate(p, 10)
  assert evaluate(p, 20, selected_type='steerUnavailable/immediateDisable') is None
  assert evaluate(p, 21).sound_event == first.sound_event
  assert evaluate(p, 61) is None
  # A previously unselected warning can be selected once; hiding isn't clear.
  p = policy()
  assert evaluate(p, 10, selected_type='other/warning') is None
  assert evaluate(p, 20).sound == Sound.A_ONCE


def test_stage_transition_and_return_do_not_replay_an_earlier_stage():
  p = policy()
  names = frozenset(('driverUnresponsive1', 'driverUnresponsive2'))
  first = evaluate(p, 10, 'driverUnresponsive1', present=names)
  second = evaluate(p, 20, 'driverUnresponsive2', present=names)
  assert first.sound == Sound.NONE and second.sound == Sound.A_THREE
  assert second.sound_event != first.sound_event
  assert evaluate(p, 30, 'driverUnresponsive1', present=names).sound_event == first.sound_event


@pytest.mark.parametrize('change', [dict(valid=False), dict(onroad=False), dict(valid_until_ns=20),
                                   dict(observed_ns=21), dict(source_epoch=True), dict(present=[]),
                                   dict(present=frozenset(('x' * 97,)))])
def test_guard_failure_cancels_and_recovery_needs_real_clear(change):
  p = policy()
  assert evaluate(p, 10)
  assert evaluate(p, 20, **change) is None
  assert evaluate(p, 21) is None
  evaluate(p, 22, present=frozenset(), selected_type='')
  assert evaluate(p, 23)


def test_clock_reset_epoch_change_old_and_conflicting_data_never_replay():
  for bad in ('clock', 'epoch', 'old', 'conflict'):
    p = policy()
    assert evaluate(p, 10)
    if bad == 'clock':
      assert evaluate(p, 9) is None
    elif bad == 'epoch':
      assert evaluate(p, 20, source_epoch=2) is None
      assert evaluate(p, 21, source_epoch=2) is None
      continue
    elif bad == 'old':
      assert evaluate(p, 20, observed_ns=9) is None
    else:
      assert evaluate(p, 20, observed_ns=10, valid_until_ns=1010, present=frozenset()) is None
    assert evaluate(p, 22) is None


@pytest.mark.parametrize('alert', ['steerSaturated/warning', 'steerUnavailable/warning',
                                  'belowSteerSpeed/permanent', 'driverUnresponsive2/warning',
                                  'fcw/permanent', 'anything'])
def test_other_visual_steering_or_collision_alerts_are_not_implicitly_mapped(alert):
  assert evaluate(policy(), 10, selected_type=alert) is None


@pytest.mark.parametrize('firmware', [(2, 0, 0, n) for n in range(15)] + [None, (9, 9, 9, 99)])
def test_only_exact_build13_and_14_admit_runtime_proposal(firmware):
  assert runtime_supported(firmware) == (firmware in ((2, 0, 0, 13), (2, 0, 0, 14)))


@pytest.mark.parametrize('timing', [0, -1, True, 1.0, None])
def test_no_implicit_operational_timing(timing):
  with pytest.raises(ValueError):
    WarningProposal(low_pulse_ns=timing, repeat_bound_ns=100)


def test_one_output_attempt_is_consumed_before_uncertain_result_no_automatic_retry():
  p = policy()
  first = evaluate(p, 10, 'driverUnresponsive2')
  assert first.start_sound and p.begin_sound(first.sound_event, 10)
  assert not p.begin_sound(first.sound_event, 11)
  again = evaluate(p, 12, 'driverUnresponsive2')
  assert again.display == 'M70' and again.sound == Sound.A_THREE
  assert not again.start_sound and not p.begin_sound(again.sound_event, 12)
  # More urgent masking withdraws the prepared attempt, but not its history.
  assert evaluate(p, 13, 'driverUnresponsive2', selected_type='other/warning') is None
  assert not p.begin_sound(first.sound_event, 14)
  assert not evaluate(p, 15, 'driverUnresponsive2').start_sound


def test_old_pending_audio_after_new_selection_or_expiry_cannot_be_attempted():
  p = policy()
  first = evaluate(p, 10, 'driverUnresponsive1')
  assert not p.begin_sound(first.sound_event, 10)  # Silent stage.
  second = evaluate(p, 20, 'driverUnresponsive2')
  assert not p.begin_sound(first.sound_event, 20)
  assert not p.begin_sound(second.sound_event, 120)  # Exact sound deadline.
  expired = evaluate(p, 120, 'driverUnresponsive2')
  assert expired.display == 'M70' and expired.sound == Sound.NONE


def test_consumed_state_is_bounded_across_many_genuine_episodes():
  p = policy()
  for n in range(500):
    now = n * 1000
    first = evaluate(p, now)
    assert p.begin_sound(first.sound_event, now)
    evaluate(p, now + 1, present=frozenset(), selected_type='')
    assert not p.attempted and not p.consumed
