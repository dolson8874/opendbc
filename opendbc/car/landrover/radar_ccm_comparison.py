"""Read-only, experimental CCM/header correspondence. Never a radar/control correction.

Frozen example from the log team's 2A0/2A3/2A4 strict-200ms study:
727.25 raw per diagnostic .01-degree tick, allowed-intercept midpoints.
Older routes have counterexamples. The numerical domain is not proof of
physical applicability, correct sign, sensor origin or missing OEM correction.
"""
import math

PROFILE = 'ccm-header-affine-2a0-2a3-2a4-example-v1'
RAW_PER_TICK = 727.25
HORIZONTAL_INTERCEPT_TICKS = 715473 / 2909
VERTICAL_INTERCEPT_TICKS = -101160847 / 5818
HORIZONTAL_DOMAIN = (158543, 178526)
VERTICAL_DOMAIN = (12545305, 12594054)


def profile_metadata():
  return {'id': PROFILE, 'experimental': True, 'source': 'header-affine trial; no direct DID observation',
          'raw_per_tick': RAW_PER_TICK, 'tick_degrees': .01,
          'horizontal_intercept_ticks': HORIZONTAL_INTERCEPT_TICKS,
          'vertical_intercept_ticks': VERTICAL_INTERCEPT_TICKS,
          'horizontal_raw_domain': HORIZONTAL_DOMAIN, 'vertical_raw_domain': VERTICAL_DOMAIN,
          'horizontal_raw_sign': -1, 'vertical_raw_sign': 1,
          'observed_diagnostic_quantization_halfwidth_deg': .005,
          'physical_angle_error_bound_deg': None, 'physical_applicability': 'UNKNOWN',
          'internal_compensation': 'UNKNOWN', 'correct_rotation_sign': 'UNKNOWN',
          'evidence': 'work/cruise-data-analysis/defender-2a4-ccm.md#ccm-alignment-joint-quantization'}


def header_angles(y_raw, v_raw, *, profile=PROFILE):
  result = {'profile': profile, 'horizontal_deg': None, 'vertical_deg': None, 'reason': 'UNSUPPORTED_PROFILE',
            'y_raw': y_raw if type(y_raw) is int else None,
            'v_raw': v_raw if type(v_raw) is int else None, 'vertical_reason': 'UNSUPPORTED_PROFILE'}
  if profile != PROFILE:
    return result
  for raw, domain, intercept, sign, axis in (
    (y_raw, HORIZONTAL_DOMAIN, HORIZONTAL_INTERCEPT_TICKS, -1, 'horizontal'),
    (v_raw, VERTICAL_DOMAIN, VERTICAL_INTERCEPT_TICKS, 1, 'vertical')):
    reason = ('INVALID_RAW' if type(raw) is not int else
              'OUTSIDE_PROFILE_DOMAIN' if not domain[0] <= raw <= domain[1] else None)
    result['reason' if axis == 'horizontal' else 'vertical_reason'] = reason
    if reason is None:
      result[axis+'_deg'] = (sign*raw/RAW_PER_TICK+intercept)*.01
  return result


def horizontal_trial(forward_m, left_m, angle_deg, sign):
  """Rotate provisional x-forward/y-left geometry; translation happens later."""
  if sign not in (-1, 1) or not all(isinstance(x, (int, float)) and math.isfinite(x)
                                  for x in (forward_m, left_m, angle_deg)) or forward_m <= 0:
    return None
  a = math.radians(sign*angle_deg)
  x, y = forward_m*math.cos(a)-left_m*math.sin(a), forward_m*math.sin(a)+left_m*math.cos(a)
  return {'trial_forward_m': x, 'trial_left_m': y, 'delta_forward_m': x-forward_m, 'delta_left_m': y-left_m,
          'rotation_deg': sign*angle_deg, 'planar_norm_m': math.hypot(x, y)}
