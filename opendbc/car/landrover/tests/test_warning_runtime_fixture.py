"""Prototype-only byte/CRC/negative vectors; no CAN or device IO."""
import itertools

import pytest
from opendbc.car.landrover.tests.warning_runtime_fixture import Command, Kind, Audio, PrototypeCodec


def commands():
  return [Command(Kind.CANCEL), Command(Kind.C1_ICON2, arm=True), Command(Kind.C1_ICON, arm=True),
          Command(Kind.ADAS_CANDIDATE, arm=True, eligible=True),
          *(Command(Kind.RUNTIME, show=s, audio=a, arm=True, level=l)
            for s, a, l in itertools.product((False, True), Audio, (False, True)))]


def base(enangle=True):
  # Independent bytes exercise preserved fields, including nonzero5/7.
  return (0x1f9, bytes((0, 1, 0, 0x80 if enangle else 0, 0, 0x51, 0xbd, 0x73)), 1)


def crc(data):
  value = 0
  for byte in data:
    value ^= byte
    for _ in range(8):
      value = ((value << 1) ^ (0x1d if value & 0x80 else 0)) & 255
  return value ^ 0xcc


@pytest.mark.parametrize('command', commands())
@pytest.mark.parametrize('counter,token', [(0, 0), (1, 1), (127, 128), (255, 255)])
@pytest.mark.parametrize('enangle', [False, True])
def test_all_prototype_packets_preserve_vehicle_fields_and_match_independent_crc(command, counter, token, enangle):
  codec = PrototypeCodec();original = base(enangle)
  assert codec.pack(original, command, counter=counter, token=token) is None
  packet = codec.pack(original, command, counter=counter, token=token, enable_fixture=True, allow_adas_fixture=True)
  address, data, bus = packet
  assert address == 0x1f9 and bus == 1 and len(data) == 8
  assert data[0] == crc(data[1:5]) and data[1] == counter and data[4] == token
  assert data[3] & 0x80 == original[1][3] & 0x80 and data[5:] == original[1][5:]
  assert data[2] == int(command.kind)
  flags = (int(command.arm) << 3) | int(command.show or command.eligible) | (int(command.level) << 4) | (int(command.audio) << 1)
  assert data[3] & 0x7f == flags
  assert codec.unpack(packet) == (command, counter, token)


@pytest.mark.parametrize('value', [-1, 256, True, 1.0, None])
def test_out_of_range_inputs_rejected(value):
  codec = PrototypeCodec()
  with pytest.raises(ValueError): codec.pack(base(), Command(Kind.CANCEL), counter=value, token=0)
  with pytest.raises(ValueError): codec.pack(base(), Command(Kind.CANCEL), counter=0, token=value)


@pytest.mark.parametrize('kind', [*range(0x11, 0x1d), 0x23, 0x31, 0xff])
def test_legacy_or_unknown_types_never_become_successor_commands(kind):
  codec = PrototypeCodec()
  values = codec.values(base());values.update(PROTOTYPE_TYPE=kind, SHOW=0, AUDIO=0, ARM=0, LEVEL=0, RESERVED=0)
  packet = codec.packer.make_can_msg('HUD_RUNTIME_PROTOTYPE', 1, values)
  values['Lkas_checksum'] = crc(packet[1][1:5])
  packet = codec.packer.make_can_msg('HUD_RUNTIME_PROTOTYPE', 1, values)
  with pytest.raises(ValueError): codec.unpack(packet)


@pytest.mark.parametrize('op', [0x00, 0x10, 0x20])
def test_disarm_forms_preserve_token_without_becoming_start(op):
  codec = PrototypeCodec();packet = codec.pack(base(), Command(Kind.CANCEL), counter=5, token=7, enable_fixture=True)
  data = bytearray(packet[1]);data[2] = op;data[0] = crc(data[1:5])
  assert codec.unpack((packet[0], bytes(data), packet[2])) == (Command(Kind.CANCEL), 5, 7)


def test_synthetic_adas_needs_additional_opt_in_and_runtime_DBC_is_unchanged():
  codec = PrototypeCodec()
  with pytest.raises(ValueError, match='ADAS_fixture_disabled'):
    codec.pack(base(), Command(Kind.ADAS_CANDIDATE, arm=True, eligible=True), counter=1, token=1, enable_fixture=True)
  from opendbc.can.dbc import DBC
  production = DBC('landrover_defender_2023').name_to_msg['HUD_OP_TO_FLEXRAY']
  assert 'PROTOTYPE_TYPE' not in production.sigs


@pytest.mark.parametrize('bit', range(8 * 5))
def test_crc_protected_single_bit_corruption_rejected(bit):
  codec = PrototypeCodec();packet = codec.pack(base(), Command(Kind.RUNTIME, show=True, arm=True), counter=0, token=0, enable_fixture=True)
  data = bytearray(packet[1]);data[bit // 8] ^= 1 << (bit % 8)
  with pytest.raises(ValueError):codec.unpack((packet[0], bytes(data), packet[2]))


@pytest.mark.parametrize('field,value', [('show', 1), ('arm', 1), ('level', 1), ('eligible', 1), ('audio', 1), ('kind', 0x30)])
def test_no_coercion_to_control_fields(field, value):
  args = dict(kind=Kind.RUNTIME, arm=True);args[field] = value
  with pytest.raises(ValueError):Command(**args)


@pytest.mark.parametrize('address,bus,length', [(0x1f8, 1, 8), (0x1f9, 0, 8), (0x1f9, 2, 8),
                                               (0x1f9, 1, 7), (0x1f9, 1, 9)])
def test_wrong_envelope_is_rejected(address, bus, length):
  with pytest.raises(ValueError):PrototypeCodec().values((address, bytes(length), bus))


@pytest.mark.parametrize('kind,flags', [(0x20, 8), (0x21, 9), (0x22, 10), (0x30, 0),
                                      (0x30, 0x28), (0x30, 0x48), (0x40, 8), (0x40, 11)])
def test_crc_correct_but_invalid_type_flags_are_rejected(kind, flags):
  codec = PrototypeCodec()
  data = bytearray(8);data[2], data[3] = kind, flags;data[0] = crc(data[1:5])
  with pytest.raises(ValueError):codec.unpack((0x1f9, bytes(data), 1))
