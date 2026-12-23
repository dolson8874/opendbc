"""PC-only SESSION codec. No sender, profile registry or operational state owner.

Wire validity is independent of supported profiles, retirement evidence and new
driver requests. Do not import this fixture from runtime vehicle modules.
"""
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_BUS, FIXTURE_DBC, FixtureFrame, bounded_int

SESSION_MESSAGE = 'DRAFT_LONG_SESSION'


class SessionOpcode(IntEnum):
  PROBE = 0
  OPEN = 1
  CLOSE = 2


@dataclass(frozen=True)
class Session:
  opcode: SessionOpcode
  baseline_sequence: int
  session_id: int
  profile_id: int


class SessionCodec:
  def __init__(self, dbc_path: Path = FIXTURE_DBC):
    self.packer = CANPacker(str(dbc_path))
    self.message = DBC(str(dbc_path)).name_to_msg[SESSION_MESSAGE]

  def pack(self, session: Session) -> FixtureFrame:
    if not isinstance(session.opcode, SessionOpcode):
      raise ValueError('opcode')
    bounded_int(session.baseline_sequence, 15, 'baseline')
    bounded_int(session.session_id, 0xFFFFFFFF, 'session_id')
    bounded_int(session.profile_id, 255, 'profile')
    if session.session_id == 0 and session.opcode != SessionOpcode.PROBE:
      raise ValueError('session_id')
    fields = {'PROTOCOL_VERSION': 1, 'SESSION_OPCODE': int(session.opcode),
              'BASELINE_SEQ': session.baseline_sequence, 'SESSION_ID': session.session_id,
              'REQUESTED_PROFILE_ID': session.profile_id, 'RESERVED_ZERO': 0, 'FRAME_CRC': 0}
    address, data, bus = self.packer.make_can_msg(SESSION_MESSAGE, FIXTURE_BUS, fields)
    # Fixed envelope CRC is separate from DBC-defined vehicle signal access.
    fields['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = self.packer.make_can_msg(SESSION_MESSAGE, bus, fields)
    return FixtureFrame(address, data, bus)

  def unpack(self, frame: FixtureFrame) -> Session:
    if frame.address != self.message.address or frame.bus != FIXTURE_BUS or frame.extended or frame.rtr:
      raise ValueError('namespace')
    if len(frame.data) != self.message.size:
      raise ValueError('length')
    fields = {name: signal.get_raw_value(frame.data) for name, signal in self.message.sigs.items()}
    if defender_crc(frame.data[:7]) != fields['FRAME_CRC']:
      raise ValueError('crc')
    if fields['PROTOCOL_VERSION'] != 1 or fields['SESSION_OPCODE'] == 3 or fields['RESERVED_ZERO'] != 0:
      raise ValueError('fields')
    opcode = SessionOpcode(fields['SESSION_OPCODE'])
    if fields['SESSION_ID'] == 0 and opcode != SessionOpcode.PROBE:
      raise ValueError('session_id')
    return Session(opcode, fields['BASELINE_SEQ'], fields['SESSION_ID'], fields['REQUESTED_PROFILE_ID'])
