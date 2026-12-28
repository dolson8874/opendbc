"""Stateless packing for common fpga-warning-runtime-prototype-v1.md.

No sender, source subscription, firmware registration, operational timing or
receiver FSM is provided. Default pack is validation-only; synthetic ADAS needs
an additional opt-in. Token freshness/leases/reset belong to paired state tests.
"""
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path

from opendbc.can.dbc import DBC
from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.values import CanBus

FIXTURE_DBC = Path(__file__).parent / 'fixtures/defender_warning_runtime_prototype.dbc'
MESSAGE = 'HUD_RUNTIME_PROTOTYPE'


class Kind(IntEnum):
  CANCEL = 0x20
  C1_ICON2 = 0x21
  C1_ICON = 0x22
  RUNTIME = 0x30
  ADAS_CANDIDATE = 0x40


class Audio(IntEnum):
  NONE = 0
  ONE = 1
  THREE = 2
  BOUNDED_REPEAT = 3


@dataclass(frozen=True)
class Command:
  kind: Kind
  show: bool = False
  audio: Audio = Audio.NONE
  arm: bool = False
  level: bool = False
  eligible: bool = False

  def __post_init__(self):
    if (not isinstance(self.kind, Kind) or not isinstance(self.audio, Audio)
        or any(type(v) is not bool for v in (self.show, self.arm, self.level, self.eligible))):
      raise ValueError('explicit_prototype_fields')
    if self.kind == Kind.RUNTIME:
      good = self.arm and not self.eligible
    elif self.kind == Kind.ADAS_CANDIDATE:
      good = self.arm and self.eligible and not self.show and not self.level and self.audio == Audio.NONE
    else:
      good = (self.arm == (self.kind != Kind.CANCEL) and not any((self.show, self.level, self.eligible))
              and self.audio == Audio.NONE)
    if not good:
      raise ValueError('invalid_prototype_type_flags')


class PrototypeCodec:
  def __init__(self):
    self.message = DBC(str(FIXTURE_DBC)).name_to_msg[MESSAGE]
    self.packer = CANPacker(str(FIXTURE_DBC))

  def values(self, frame):
    address, data, bus = frame
    if address != self.message.address or bus != CanBus.CAN2FLEXRAY or not isinstance(data, bytes) or len(data) != self.message.size:
      raise ValueError('prototype_ID_bus_DLC')
    return {name: int(sig.get_raw_value(data)) for name, sig in self.message.sigs.items()}

  def pack(self, base, command, *, counter, token, enable_fixture=False, allow_adas_fixture=False):
    if not isinstance(command, Command):
      raise ValueError('validated_prototype_command_required')
    if (any(type(v) is not int or not 0 <= v <= 255 for v in (counter, token))
        or any(type(v) is not bool for v in (enable_fixture, allow_adas_fixture))):
      raise ValueError('prototype_uint8_and_explicit_opt_in')
    old = self.values(base)
    if not enable_fixture:
      return None
    if command.kind == Kind.ADAS_CANDIDATE and not allow_adas_fixture:
      raise ValueError('ADAS_fixture_disabled')
    values = {name: old[name] for name in ('EnAngle', 'BYTE5_RAW', 'BYTE6_RAW', 'BYTE7_RAW')}
    values.update(Lkas_checksum=0, counter=counter, EVENT_TOKEN=token, PROTOTYPE_TYPE=int(command.kind),
                  SHOW=int(command.show or command.eligible), AUDIO=int(command.audio),
                  ARM=int(command.arm), LEVEL=int(command.level), RESERVED=0)
    frame = self.packer.make_can_msg(MESSAGE, CanBus.CAN2FLEXRAY, values)
    # Fixed protocol CRC coverage, not a duplicate vehicle signal decoder.
    values['Lkas_checksum'] = defender_crc(frame[1][1:5])
    return self.packer.make_can_msg(MESSAGE, CanBus.CAN2FLEXRAY, values)

  def unpack(self, frame):
    values = self.values(frame)
    if values['Lkas_checksum'] != defender_crc(frame[1][1:5]) or values['RESERVED']:
      raise ValueError('prototype_CRC_or_reserved_flags')
    raw = values['PROTOTYPE_TYPE']
    # Existing zero/10 packets disarm the prototype; never reinterpret old starts.
    kind = Kind.CANCEL if raw in (0, 0x10, 0x20) else Kind(raw)
    return Command(kind, show=bool(values['SHOW']) if kind != Kind.ADAS_CANDIDATE else False,
                   audio=Audio(values['AUDIO']), arm=bool(values['ARM']), level=bool(values['LEVEL']),
                   eligible=bool(values['SHOW']) if kind == Kind.ADAS_CANDIDATE else False), values['counter'], values['EVENT_TOKEN']
