import math
import json

import pytest

from opendbc.car.landrover.radar_ccm_comparison import header_angles, horizontal_trial, profile_metadata
from opendbc.car.landrover.radar_dbc import RadarLayout


def test_named_dbc_fields_against_independent_recorded_vector():
  layout = RadarLayout('landrover_defender_radar_can1')
  payloads = dict(zip(layout.alignment_headers, map(bytes.fromhex, ('8bb2515fb895f405', '0b0bee5f3178bc75')), strict=True))
  y, v = layout.alignment_raw(payloads)
  assert y == 168631 and v == 12573718
  assert header_angles(y, v)['horizontal_deg'] == pytest.approx(.14, abs=.005)
  assert profile_metadata()['physical_angle_error_bound_deg'] is None


@pytest.mark.parametrize('raw', [158543, 168631, 178526])
def test_frozen_horizontal_example(raw):
  result = header_angles(raw, 12545305)
  assert result['reason'] is None
  assert result['horizontal_deg'] == pytest.approx((-raw/727.25+715473/2909)*.01)


@pytest.mark.parametrize('raw', [None, float('nan'), 158542, 178527, True, -1])
def test_outside_experimental_domain_is_not_a_physical_calibration(raw):
  assert header_angles(raw, 0)['horizontal_deg'] is None
  json.dumps(header_angles(raw, raw), allow_nan=False)


def test_unsupported_profile_and_pitch_are_independent():
  assert header_angles(168631, 12573718, profile='unknown')['reason'] == 'UNSUPPORTED_PROFILE'
  result = header_angles(168631, 0)
  assert result['reason'] is None and result['vertical_reason'] == 'OUTSIDE_PROFILE_DOMAIN'
  assert result['vertical_deg'] is None


@pytest.mark.parametrize('x,y,angle', [(8., .4, 0), (30., -.3, .2), (100., .9, -.7)])
@pytest.mark.parametrize('sign', [-1, 1])
def test_rotation_sign_norm_and_inverse(x, y, angle, sign):
  q = horizontal_trial(x, y, angle, sign)
  assert q['planar_norm_m'] == pytest.approx(math.hypot(x, y))
  back = horizontal_trial(q['trial_forward_m'], q['trial_left_m'], angle, -sign)
  assert back['trial_forward_m'] == pytest.approx(x)
  assert back['trial_left_m'] == pytest.approx(y)
  if angle == 0:
    assert q['delta_forward_m'] == q['delta_left_m'] == 0


@pytest.mark.parametrize('args', [(0, 0, .2, 1), (2, 0, float('nan'), 1), (2, 0, None, 1), (2, 0, .2, 0)])
def test_invalid_rotation_input(args):
  assert horizontal_trial(*args) is None
