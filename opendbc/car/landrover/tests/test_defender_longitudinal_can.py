import itertools
import math

import pytest

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.defender_longitudinal_can import DefenderLongitudinalPacker, RequestKind
from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, MESSAGE, FixtureFrame, RequestCodec
from opendbc.car.landrover.tests.longitudinal_rtl_compare import envelope_cases


@pytest.fixture
def formatter():
  return DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=1)


def test_real_can_data_matches_independent_request_vectors(formatter):
  reference = RequestCodec()
  cases = [case for case in envelope_cases() if case.valid]
  assert cases
  for case in cases:
    request = reference.unpack(case.frame)
    result = formatter.pack(kind=RequestKind(int(request.kind)), sequence=request.sequence,
                            activation_id=request.session_id, acceleration_mps2=request.acceleration_mps2)
    assert (result.address, result.dat, result.src) == (case.frame.address, case.frame.data, case.frame.bus)


def test_nonactive_and_active_zero_have_distinct_wire_intents(formatter):
  frames = [formatter.pack(kind=kind, sequence=0, activation_id=0x12345678, acceleration_mps2=0)
            for kind in RequestKind]
  assert len({frame.dat for frame in frames}) == 3
  assert frames[1].dat.hex() == '50785634120000e7'
  assert frames[2].dat.hex() == '6078563412000031'
  for kind in (RequestKind.INACTIVE, RequestKind.CANCEL):
    with pytest.raises(ValueError, match='inactive_value'):
      formatter.pack(kind=kind, sequence=0, activation_id=1, acceleration_mps2=0.001)


def test_invalid_input_is_rejected_before_packer_masks_values(formatter):
  valid = dict(kind=RequestKind.ACTIVE, sequence=0, activation_id=1, acceleration_mps2=0)
  invalid = [('kind', value) for value in (True, 1, 3)]
  invalid += [('sequence', value) for value in (True, -1, 16, 1.5)]
  invalid += [('activation_id', value) for value in (True, 0, -1, 1 << 32)]
  invalid += [('acceleration_mps2', value) for value in
              (True, None, '1', math.nan, math.inf, -math.inf, 10**1000, -32.769, 32.768,
               math.nextafter(-32.768, -math.inf), math.nextafter(32.767, math.inf))]
  for name, value in invalid:
    with pytest.raises(ValueError):
      formatter.pack(**{**valid, name: value})


def test_formatter_uses_explicit_dbc_names_address_positions_and_scale(tmp_path):
  original = FIXTURE_DBC.read_text()
  changed = original.replace('BO_ 497 ', 'BO_ 1194 ').replace('CM_ BO_ 497 ', 'CM_ BO_ 1194 ')
  changed = changed.replace('PROTOCOL_VERSION : 6|2', 'PROTOCOL_VERSION : 4|2')
  changed = changed.replace('REQUEST_KIND : 4|2', 'REQUEST_KIND : 6|2')
  changed = changed.replace('(0.001,0)', '(0.002,0)')
  dbc = tmp_path / 'relocated.dbc'
  dbc.write_text(changed)
  formatter = DefenderLongitudinalPacker(CANPacker(str(dbc)), message_name=MESSAGE, bus=2)
  inactive = formatter.pack(kind=RequestKind.CANCEL, sequence=7, activation_id=1, acceleration_mps2=0)
  assert (inactive.address, inactive.src, inactive.dat[0]) == (1194, 2, 0x97)
  frame = formatter.pack(kind=RequestKind.ACTIVE, sequence=7, activation_id=1, acceleration_mps2=2)
  assert RequestCodec(dbc).unpack(FixtureFrame(frame.address, frame.dat)).acceleration_mps2 == 2


def test_bad_message_definition_never_yields_a_silent_empty_frame(tmp_path):
  original = FIXTURE_DBC.read_text()
  replacements = [
    ('BO_ 497 ', 'BO_ 2048 '),
    ('DRAFT_LONG_REQUEST: 8', 'DRAFT_LONG_REQUEST: 7'),
    ('REQUEST_SEQ : 0|4', 'REQUEST_SEQ : 0|5'),
    ('REQUEST_SEQ : 0|4', 'REQUEST_SEQ : 1|4'),
    ('FRAME_CRC : 56|8', 'FRAME_CRC : 48|8'),
    ('SESSION_ID : 8|32@1+', 'SESSION_ID : 8|32@1-'),
    ('SESSION_ID : 8|32@1+', 'SESSION_ID : 8|32@0+'),
    ('SESSION_ID : 8|32@1+ (1,0)', 'SESSION_ID : 8|32@1+ (2,0)'),
    ('(0.001,0)', '(0,0)'), ('(0.001,0)', '(-0.001,0)'), ('(0.001,0)', '(0.001,1)'),
    ('REQUEST_SEQ', 'MISSING_SEQ'),
  ]
  for index, (old, new) in enumerate(replacements):
    dbc = tmp_path / f'invalid_{index}.dbc'
    dbc.write_text(original.replace(old, new))
    with pytest.raises(ValueError):
      DefenderLongitudinalPacker(CANPacker(str(dbc)), message_name=MESSAGE, bus=1)
  for bus in (True, -1, 256, 1.5):
    with pytest.raises(ValueError, match='bus'):
      DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=bus)


def test_existing_operational_dbcs_have_no_new_request_registration():
  for dbc_name, message in itertools.product(('landrover_defender_2023', 'landrover_defender_radar_can1'),
                                            (MESSAGE, 'LONG_OP_TO_FLEXRAY')):
    with pytest.raises(ValueError, match='message_not_defined'):
      DefenderLongitudinalPacker(CANPacker(dbc_name), message_name=message, bus=1)
