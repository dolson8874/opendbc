"""DBC codec and opt-in PC fixture for byte wire-v1; no sender or permission.

ID and fields use the supplied runtime or private fixture DBC. The codec
provides no controller eligibility, firmware verification or transport owner.
"""
from dataclasses import dataclass
from pathlib import Path

from opendbc.can.packer import CANPacker
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.warning_byte_trial import ByteTrial, _payload_names
from opendbc.car.landrover.warning_coordinate_trial import layout

CANDIDATE_PROFILE = 'warning_fr31_byte_trial_v1'
CANDIDATE_IDENTITY = (2, 0, 0, 14)
CANDIDATE_BUS = 1
OPERATIONS = {'OR': 1, 'MASKED_SET': 2}


@dataclass(frozen=True)
class DecodedByteRequest:
  counter: int
  token: int
  trial: ByteTrial | None


class ByteWireCodec:
  def __init__(self, packer, message_name):
    self.packer = packer
    self.message = packer.dbc.name_to_msg[message_name]

  def encode(self, *, counter, trial=None, token=0):
    if type(counter) is not int or not 0 <= counter <= 255 or type(token) is not int or not 0 <= token <= 255:
      raise ValueError('invalid_counter_or_token')
    values = dict(TRANSPORT_COUNTER=counter, COMMAND_KIND=0, EVENT_TOKEN=0)
    if trial is not None:
      if not isinstance(trial, ByteTrial) or not token:
        raise ValueError('active_request_required')
      values.update(COMMAND_KIND=0x50, EVENT_TOKEN=token, CLASS2=trial.selector - 1,
                    PAYLOAD_INDEX=trial.plan()['payloadIndex'], TARGET_MASK=trial.mask,
                    TARGET_VALUE=trial.value, OPERATION_RAW=OPERATIONS[trial.operation])
    elif token:
      raise ValueError('canonical_neutral_required')
    _, data, _ = self.packer.make_can_msg(self.message.name, CANDIDATE_BUS, values)
    # Fixed protocol CRC framing; signal semantics above use only the DBC/API.
    values['PACKET_CRC'] = defender_crc(data[1:])
    return self.packer.make_can_msg(self.message.name, CANDIDATE_BUS, values)

  def decode(self, address, bus, data):
    """Stateless form check only: counter freshness/token acceptance is separate."""
    if type(address) is not int or address != self.message.address or type(bus) is not int or bus != CANDIDATE_BUS:
      raise ValueError('wrong_address_or_bus')
    if not isinstance(data, bytes) or len(data) != self.message.size:
      raise ValueError('invalid_byte_command_envelope')
    get = lambda name: int(self.message.sigs[name].get_raw_value(data))
    if get('PACKET_CRC') != defender_crc(data[1:]):
      raise ValueError('invalid_byte_command_crc')
    counter, kind, token = get('TRANSPORT_COUNTER'), get('COMMAND_KIND'), get('EVENT_TOKEN')
    if kind == 0:
      if any(get(n) for n in self.message.sigs if n not in ('PACKET_CRC', 'TRANSPORT_COUNTER')):
        raise ValueError('noncanonical_neutral')
      return DecodedByteRequest(counter, 0, None)
    if kind != 0x50 or not token or get('COORD_RESERVED'):
      raise ValueError('invalid_active_command')
    operation = {v: k for k, v in OPERATIONS.items()}.get(get('OPERATION_RAW'))
    index = get('PAYLOAD_INDEX')
    names = _payload_names(layout()[0])
    if operation is None or index >= len(names):
      raise ValueError('invalid_coordinate_or_operation')
    return DecodedByteRequest(counter, token, ByteTrial(get('CLASS2') + 1, names[index], get('TARGET_MASK'),
                                                      get('TARGET_VALUE'), operation))


class ByteWireFixture(ByteWireCodec):
  def __init__(self, *, enable_fixture=False):
    if type(enable_fixture) is not bool:
      raise ValueError('explicit_fixture_opt_in')
    self.enabled = enable_fixture
    super().__init__(CANPacker(str(Path(__file__).with_name('warning_coordinate_trial.dbc'))), 'FR31_BYTE_TRIAL_V1_FIXTURE')

  def encode(self, **kwargs):
    if not self.enabled:
      raise ValueError('fixture_disabled')
    return super().encode(**kwargs)
