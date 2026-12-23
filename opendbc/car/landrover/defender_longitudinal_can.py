"""Explicit DBC formatter for the proposed Defender request envelope.

No default message, bus, sender, operational profile or control authorization is
provided. The current CarController does not call this module. Encoding bounds
are representational, not vehicle acceleration limits or an OEM conversion.
"""
import math
from enum import IntEnum

from opendbc.can.packer import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.landrovercan import defender_crc


class RequestKind(IntEnum):
  INACTIVE = 0
  ACTIVE = 1
  CANCEL = 2


class DefenderLongitudinalPacker:
  def __init__(self, packer: CANPacker, *, message_name: str, bus: int):
    if type(bus) is not int or not 0 <= bus <= 255:
      raise ValueError('bus')
    message = packer.dbc.name_to_msg.get(message_name)
    if message is None:
      raise ValueError('message_not_defined')
    if message.size != 8 or not 0 <= message.address < 0x800:
      raise ValueError('standard_eight_byte_envelope')
    widths = {'PROTOCOL_VERSION': 2, 'REQUEST_KIND': 2, 'REQUEST_SEQ': 4,
              'SESSION_ID': 32, 'ACCEL_REQUEST_MPS2': 16, 'FRAME_CRC': 8}
    if message.sigs.keys() != widths.keys():
      raise ValueError('request_signals')
    occupied = set()
    for name, width in widths.items():
      signal = message.sigs[name]
      bits = set(range(signal.start_bit, signal.start_bit + signal.size))
      if (signal.size != width or not signal.is_little_endian or
          signal.is_signed != (name == 'ACCEL_REQUEST_MPS2') or
          not bits <= set(range(64)) or bits & occupied or signal.calc_checksum is not None):
        raise ValueError('request_layout')
      occupied |= bits
      if name != 'ACCEL_REQUEST_MPS2' and (signal.factor != 1 or signal.offset != 0):
        raise ValueError('integer_header')
    # Fixed envelope CRC protects bytes 0..6 and occupies byte 7. Other signal
    # positions/address/scale come from the caller's explicitly selected DBC.
    if message.sigs['FRAME_CRC'].start_bit != 56:
      raise ValueError('crc_placement')
    acceleration = message.sigs['ACCEL_REQUEST_MPS2']
    if not math.isfinite(acceleration.factor) or acceleration.factor <= 0 or acceleration.offset != 0:
      raise ValueError('acceleration_encoding')
    self.packer, self.message, self.bus = packer, message, bus

  def pack(self, *, kind: RequestKind, sequence: int, activation_id: int,
           acceleration_mps2: float) -> CanData:
    if not isinstance(kind, RequestKind):
      raise ValueError('kind')
    for name, value, signal_name in (('sequence', sequence, 'REQUEST_SEQ'),
                                     ('activation_id', activation_id, 'SESSION_ID')):
      if type(value) is not int or not 0 <= value < (1 << self.message.sigs[signal_name].size):
        raise ValueError(name)
    if activation_id == 0:
      raise ValueError('activation_id')
    value = acceleration_mps2
    if isinstance(value, bool) or not isinstance(value, (int, float)):
      raise ValueError('acceleration')
    try:
      finite = math.isfinite(value)
    except OverflowError:
      finite = False
    if not finite:
      raise ValueError('acceleration')
    signal = self.message.sigs['ACCEL_REQUEST_MPS2']
    minimum, maximum = -(1 << (signal.size - 1)), (1 << (signal.size - 1)) - 1
    if not minimum * signal.factor <= value <= maximum * signal.factor:
      raise ValueError('representation_range')
    rounded = math.floor(value / signal.factor + 0.5)
    if not minimum <= rounded <= maximum:
      raise ValueError('rounded_range')
    if kind != RequestKind.ACTIVE and value != 0:
      raise ValueError('inactive_value')
    fields = {'PROTOCOL_VERSION': 1, 'REQUEST_KIND': int(kind), 'REQUEST_SEQ': sequence,
              'SESSION_ID': activation_id, 'ACCEL_REQUEST_MPS2': value, 'FRAME_CRC': 0}
    _, data, _ = self.packer.make_can_msg(self.message.name, self.bus, fields)
    fields['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = self.packer.make_can_msg(self.message.name, self.bus, fields)
    return CanData(address, data, bus)
