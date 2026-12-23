import itertools
from dataclasses import replace

import pytest

from opendbc.can.dbc import DBC
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, OPERATIONAL_PROFILES, FixtureFrame, RequestCodec
from opendbc.car.landrover.tests.longitudinal_session_fixture import Session, SessionCodec, SessionOpcode
from opendbc.car.landrover.tests.longitudinal_status_fixture import ReportedState, Status, StatusCodec


@pytest.fixture
def codec():
  return SessionCodec()


@pytest.mark.parametrize('opcode,sequence,sid,profile', list(itertools.product(
  SessionOpcode, (0, 7, 15), (0, 1, 0x12345678, 0xFFFFFFFF), (0, 0xFE, 255))))
def test_session_roundtrip_and_structural_zero_sid_rule(codec, opcode, sequence, sid, profile):
  session = Session(opcode, sequence, sid, profile)
  if opcode != SessionOpcode.PROBE and sid == 0:
    with pytest.raises(ValueError, match='session_id'):
      codec.pack(session)
    return
  frame = codec.pack(session)
  assert codec.unpack(frame) == session
  assert frame.address == codec.message.address and frame.bus == 1
  assert frame.data[0] == 0x40 | (int(opcode) << 4) | sequence
  assert frame.data[1:5] == sid.to_bytes(4, 'little')
  assert frame.data[5:7] == bytes((profile, 0))
  assert frame.data[7] == defender_crc(frame.data[:7])


@pytest.mark.parametrize('field,value', [
  ('opcode', 1), ('opcode', True), ('opcode', 3),
  ('baseline_sequence', -1), ('baseline_sequence', 16), ('baseline_sequence', True),
  ('session_id', -1), ('session_id', 0x100000000), ('session_id', True),
  ('profile_id', -1), ('profile_id', 256), ('profile_id', True),
])
def test_session_pack_rejects_masking_invalid_values(codec, field, value):
  with pytest.raises(ValueError):
    codec.pack(replace(Session(SessionOpcode.OPEN, 1, 1, 0xFE), **{field: value}))


@pytest.mark.parametrize('bit', range(64))
def test_session_every_bit_corruption_rejected(codec, bit):
  frame = codec.pack(Session(SessionOpcode.OPEN, 1, 0x12345678, 0xFE))
  data = bytearray(frame.data)
  data[bit // 8] ^= 1 << (bit % 8)
  with pytest.raises(ValueError):
    codec.unpack(replace(frame, data=bytes(data)))


@pytest.mark.parametrize('version,opcode,reserved,sid', list(itertools.product(range(4), range(4), (0, 1, 128, 255), (0, 1))))
def test_session_recomputed_crc_does_not_bypass_fields(codec, version, opcode, reserved, sid):
  fields = {'PROTOCOL_VERSION': version, 'SESSION_OPCODE': opcode, 'BASELINE_SEQ': 15,
            'SESSION_ID': sid, 'REQUESTED_PROFILE_ID': 0, 'RESERVED_ZERO': reserved, 'FRAME_CRC': 0}
  address, data, bus = codec.packer.make_can_msg(codec.message.name, 1, fields)
  fields['FRAME_CRC'] = defender_crc(data[:7])
  address, data, bus = codec.packer.make_can_msg(codec.message.name, bus, fields)
  frame = FixtureFrame(address, data, bus)
  valid = version == 1 and opcode != 3 and reserved == 0 and (opcode == 0 or sid != 0)
  if valid:
    assert codec.unpack(frame) == Session(SessionOpcode(opcode), 15, sid, 0)
  else:
    with pytest.raises(ValueError):
      codec.unpack(frame)


@pytest.mark.parametrize('length', [length for length in range(16) if length != 8])
def test_session_length(codec, length):
  frame = codec.pack(Session(SessionOpcode.PROBE, 0, 0, 0))
  with pytest.raises(ValueError, match='length'):
    codec.unpack(replace(frame, data=(frame.data + bytes(8))[:length]))


@pytest.mark.parametrize('changes', [
  {'bus': 0}, {'bus': 2}, {'bus': 255}, {'address': 0x4AA},
  {'extended': True}, {'rtr': True}, {'extended': True, 'rtr': True},
])
def test_session_routing_and_flags(codec, changes):
  frame = codec.pack(Session(SessionOpcode.CLOSE, 15, 1, 0xFE))
  with pytest.raises(ValueError, match='namespace'):
    codec.unpack(replace(frame, **changes))


def test_structural_open_is_not_profile_permission_or_another_namespace(codec):
  frame = codec.pack(Session(SessionOpcode.OPEN, 0, 1, 0))
  assert codec.unpack(frame).profile_id == 0
  assert OPERATIONAL_PROFILES == ()
  for other in (RequestCodec(), StatusCodec()):
    with pytest.raises(ValueError, match='namespace'):
      other.unpack(frame)
  status = StatusCodec().pack(Status(ReportedState.READY, 0, 1, 0xFE))
  with pytest.raises(ValueError, match='namespace'):
    codec.unpack(status)
  messages = DBC(str(FIXTURE_DBC)).name_to_msg
  assert len({messages[name].address for name in ('DRAFT_LONG_REQUEST', 'DRAFT_LONG_SESSION', 'DRAFT_LONG_STATUS')}) == 3
