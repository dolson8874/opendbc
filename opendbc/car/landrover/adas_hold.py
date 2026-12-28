"""Build13 display-context trial inputs. No sender or persistent arming state.

The modified OEM M63 remains a hypothesis, not a proven launch permission.
CAN fields use the production DBC; checksum bytes use the existing CRC model.
"""
from opendbc.can.dbc import DBC
from opendbc.car.landrover.landrovercan import defender_adas_crc8

LEASE_NS = 200_000_000


class HoldInputs:
  def __init__(self, started_ns):
    dbc = DBC('landrover_defender_2023')
    self.messages = {dbc.name_to_msg[name].address: dbc.name_to_msg[name] for name in
                     ('GearPRND', 'WheelSpeedFront', 'WheelSpeedRear', 'GasPedal_ON', 'StopAndGo', 'ADAS')}
    self.by_name = {m.name: m for m in self.messages.values()}
    self.started = started_ns
    self.samples = {}
    self.arm_after = None
    self.released = False
    self.edge = None

  def cancel(self):
    self.arm_after = None
    self.released = False
    self.edge = None

  def arm(self, after_ns):
    self.cancel()
    self.arm_after = after_ns

  def observe(self, address, bus, data, stamp, now):
    if bus != 0 or address not in self.messages:
      return
    msg = self.messages[address]
    old = self.samples.get(msg.name)
    if (type(stamp) is not int or not self.started <= stamp <= now or now - stamp >= LEASE_NS
        or len(data) != msg.size or (old is not None and stamp < old[0])):
      self.samples.pop(msg.name, None)
      self.cancel()
      return
    if old is not None and stamp == old[0]:
      if data != old[1]:
        self.samples.pop(msg.name, None)
        self.cancel()
      return
    if msg.name == 'ADAS' and defender_adas_crc8(data[1]) != msg.sigs['NEW_SIGNAL_1'].get_raw_value(data):
      self.samples.pop(msg.name, None)
      self.cancel()
      return
    self.samples[msg.name] = stamp, data
    if msg.name == 'ADAS' and self.arm_after is not None and stamp >= self.arm_after:
      down = bool(msg.sigs['ADAS_BTN'].get_raw_value(data))
      if not down:
        self.released = True
      elif self.released and self.edge is None:
        self.edge = stamp
        self.released = False

  def reason(self, now):
    for name in self.by_name:
      sample = self.samples.get(name)
      if sample is None or not 0 <= now - sample[0] < LEASE_NS:
        return 'ADAS_INPUT_EXPIRED'

    def raw(name, signal):
      return self.by_name[name].sigs[signal].get_raw_value(self.samples[name][1])

    if raw('GearPRND', 'PRND') != 3:
      return 'DRIVE_REQUIRED'
    if any(raw(name, sig) != 0 for name in ('WheelSpeedFront', 'WheelSpeedRear') for sig in ('SpeedLeft', 'SpeedRight')):
      return 'ADAS_STOP_REQUIRED'
    if raw('GasPedal_ON', 'GasPedalDriver') or raw('StopAndGo', 'BrakeDriver'):
      return 'PEDAL_PRESSED'
    return 'READY'

  def take_edge(self, now):
    edge = self.edge
    self.edge = None
    if edge is not None and 0 <= now - edge < LEASE_NS:
      self.arm_after = None
      return edge
    return None
