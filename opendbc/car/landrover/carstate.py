import math
from opendbc.can import CANDefine
from opendbc.can.dbc import DBC as DbcLayout
from opendbc.can.parser import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import CarStateBase
from opendbc.car.landrover import cruise_hud
from opendbc.car.landrover.values import DBC, CanBus, CarControllerParams, LandroverFlags, defender_acc_linked
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.landrover.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type


class CarState(CarStateBase, MadsCarState):
  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)
    can_define = CANDefine(DBC[CP.carFingerprint]["pt"])

    if CP.flags & LandroverFlags.FLEXRAY_HARNESS:
      self.shifter_values = can_define.dv["GearPRND"]["PRND"]
      self.VM = VehicleModel(CP)
    else:
      self.shifter_values = can_define.dv["GEAR_PRND"]["GEAR_SHIFT"]

    self.is_metric = True
    self.params = CarControllerParams(CP)
    self.wheelbase = CP.wheelbase

    self.lc_button = 0
    if CP.flags & LandroverFlags.CRUISE_HUD_BENCH:
      dbc_name = DBC[CP.carFingerprint][Bus.pt]
      self.cruise_hud = cruise_hud.CruiseHud(dbc_name)
      self.lkas_button_message = DbcLayout(dbc_name).name_to_msg["LKAS_BTN"]
      self.lkas_button_signal = self.lkas_button_message.sigs["LKAS_Btn_on"]
    self.block_hud_enable = True
    self.manual_lkas_armed = False
    self.manual_lkas_on = False
    self.lkas_button_received_ns: int | None = None
    self.linked_lkas_state: bool | None = None
    self.linked_lkas_events = []

  def check_lkas_input(self, now_ns):
    # Unknown ACC semantics block linked steering, but do not revoke a fresh
    # driver LKAS authorization. Only a new valid ACC/button request may enable.
    if (not self.cruise_hud.transport_valid or
        (self.lkas_button_received_ns is not None and now_ns - self.lkas_button_received_ns >= cruise_hud.LKAS_BUTTON_TIMEOUT_NS)):
      self.manual_lkas_armed = False
      self.manual_lkas_on = False
      self.lkas_button_received_ns = None
      self.linked_lkas_state = None

  def update_cruise_hud(self, can_packets, now_ns):
    self.linked_lkas_events = []
    manual_lkas = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
    previous = self.cruise_hud.active
    self.cruise_hud.expire(now_ns)
    if manual_lkas:
      self.check_lkas_input(now_ns)
    continuous = self.cruise_hud.active is not None
    unit_message = self.cruise_hud.units.message
    for received_ns, frames in can_packets:
      if not 0 <= now_ns - received_ns < cruise_hud.TIMEOUT_NS:
        continue
      for address, data, bus in frames:
        if bus == cruise_hud.UNIT_BUS and address == unit_message.address and len(data) == unit_message.size:
          self.cruise_hud.units.receive(data, received_ns)
        elif bus == cruise_hud.BUS and address == self.cruise_hud.message.address and len(data) == self.cruise_hud.message.size:
          self.cruise_hud.receive(data, received_ns)
          continuous &= self.cruise_hud.active is not None
          if manual_lkas:
            self.check_lkas_input(received_ns)
        elif (manual_lkas and bus == CanBus.UNDERBODY and address == self.lkas_button_message.address and
              len(data) == self.lkas_button_message.size and self.cruise_hud.transport_valid):
          self.lkas_button_received_ns = received_ns
          button_on = bool(self.lkas_button_signal.get_raw_value(data))
          if defender_acc_linked(self.CP):
            if self.linked_lkas_state is not None and button_on != self.linked_lkas_state:
              self.linked_lkas_events.extend((structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True),
                                              structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=False)))
            self.linked_lkas_state = button_on
          if not button_on:
            self.manual_lkas_armed = True
          self.manual_lkas_on = button_on and self.manual_lkas_armed
    self.block_hud_enable = previous is not False or not continuous
    self.cruise_hud.units.expire(now_ns)

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    if self.CP.flags & LandroverFlags.FLEXRAY_HARNESS:
      return self.update_can_defender(can_parsers)

    cp = can_parsers[Bus.pt]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.is_metric = True

    ret.seatbeltUnlatched = (cp.vl["SEAT_BELT"]["SEAT_BELT_DRIVER"]  == 0)
    ret.seatbeltUnlatched = False
    ret.doorOpen = False

    self.parse_wheel_speeds(ret,
      cp.vl["SPEED_01"]["SPEED01"],
      cp.vl["SPEED_02"]["SPEED02"],
      cp.vl["SPEED_01"]["SPEED01"],
      cp.vl["SPEED_02"]["SPEED02"],
    )

    ret.standstill = ret.vEgoRaw < 0.01

    eps_angle = cp.vl["EPS_01"]
    ret.steeringAngleDeg = eps_angle["STEER_ANGLE01"]
    rate = eps_angle["STEER_RATE01"]
    ret.steeringRateDeg = -rate if eps_angle["STEER_RATE_NEGATIVE"] else rate

    ret.steeringTorque = cp.vl["EPS_04"]["STEER_TORQUE04"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["TURN_SIGNAL"]['LEFT_BLINK'],cp.vl["TURN_SIGNAL"]['RIGHT_BLINK'])

    gear = cp.vl["GEAR_PRND"]["GEAR_SHIFT"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    ret.deprecated.brake = 0
    ret.brakePressed = (cp.vl["CRUISE_CONTROL"]['DRIVER_BRAKE'] == 1)

    gas = (cp.vl["ACCELATOR_DRIVER"]["ACCELATOR_DRIVER"])
    ret.gasPressed = gas >= 1

    if self.CP.deprecated.enableBsm:
      ret.leftBlindspot  = cp.vl["LEFT_ALERT"]["LEFT_ALERT_1"] != 0
      ret.rightBlindspot = cp.vl["RIGHT_ALERT"]["RIGHT_ALERT_1"] != 0
    else:
      ret.leftBlindspot = False
      ret.rightBlindspot = False

    ret.stockAeb = False

    ret.blockPcmEnable = False

    ret.cruiseState.available = cp.vl["CRUISE_CONTROL"]["CRUISE_ON"] == 1
    ret.cruiseState.enabled = cp.vl["CRUISE_CONTROL"]["CRUISE_ON"] == 1
    ret.cruiseState.speed = ret.vEgoRaw
    ret.cruiseState.standstill = False

    return ret, ret_sp

  def update_can_defender(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.is_metric = True

    ret.seatbeltUnlatched = (cp.vl["SeatBelt"]["SeatBelt_Driver"]  == 0)
    ret.doorOpen = not any([cp.vl["DoorStatus"]["FrontLeftDoor"],
         cp.vl["DoorStatus"]["FrontRightDoor"],
         cp.vl["DoorStatus"]["RearLeftDoor"],
         cp.vl["DoorStatus"]["RearRightDoor"]])

    self.parse_wheel_speeds(ret,
      cp.vl["WheelSpeedFront"]["SpeedLeft"],
      cp.vl["WheelSpeedFront"]["SpeedRight"],
      cp.vl["WheelSpeedRear"]["SpeedLeft"],
      cp.vl["WheelSpeedRear"]["SpeedRight"],
    )

    ret.standstill = ret.vEgoRaw < 0.01

    swm_angle = cp.vl["SWM_Angle"]
    ret.steeringAngleDeg = swm_angle["SteerAngle"]
    steer_rate = swm_angle["SteerRate"]
    ret.steeringRateDeg = -steer_rate if swm_angle["SteerRateNegative"] else steer_rate

    # Defender WIP polarity hypothesis: CAN0 0x2E byte 1 bit 6 indicates rightward effort.
    swm_torque = cp.vl["SWM_Torque"]
    magnitude = swm_torque["TorqueDriver"]
    ret.steeringTorque = -magnitude if swm_torque["NEW_SIGNAL_2"] else magnitude
    ret.steeringTorqueEps = cp.vl["PSCM_Out"]["AngleTorque"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["HandleSignal"]['TurnLeft'],cp.vl["HandleSignal"]['TurnRight'])

    gear = cp.vl["GearPRND"]["PRND"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    # Estimate yaw in rad/s using the nominal vehicle model. Positive is left in forward drive.
    yaw_speed = 0.0 if ret.standstill else max(ret.vEgo, 0.0)
    if ret.gearShifter == structs.CarState.GearShifter.reverse:
      yaw_speed = -yaw_speed
    ret.yawRate = self.VM.yaw_rate(math.radians(ret.steeringAngleDeg), yaw_speed, roll=0.0)

    ret.deprecated.brake = cp.vl["Info02"]["BrakePedalPos"]
    ret.brakePressed = cp.vl["StopAndGo"]["BrakeDriver"] == 1
    ret.gasPressed = cp.vl["GasPedal_ON"]["GasPedalDriver"] == 1

    if self.CP.deprecated.enableBsm:
      ret.leftBlindspot = cp.vl["BlindSpot"]["LeftBS"] == 4
      ret.rightBlindspot = cp.vl["BlindSpot"]["RightBS"] == 4

    ret.stockAeb = False

    if self.CP.flags & LandroverFlags.CRUISE_HUD_BENCH:
      ret_sp.defenderHud.receivedMonoTime = self.cruise_hud.received_ns
      ret_sp.defenderHud.transportValid = self.cruise_hud.transport_valid
      hud_state = structs.CarStateSP.DefenderHud.State
      ret_sp.defenderHud.state = (hud_state.lateralHold if self.cruise_hud.lateral_hold else
                                 hud_state.on if self.cruise_hud.active is True else
                                 hud_state.off if self.cruise_hud.active is False else hud_state.unknown)
      ret.cruiseState.enabled = self.cruise_hud.active is True
      # Zero is the existing shared PCM helper's unavailable sentinel, not a
      # guessed target. It becomes V_CRUISE_UNSET and a dash in the normal HUD.
      ret.cruiseState.speed = self.cruise_hud.set_speed_mps or 0.
      ret.cruiseState.speedCluster = ret.cruiseState.speed
      ret_sp.stockCruiseSetSpeedKph = self.cruise_hud.set_speed_kph
      ret_sp.stockCruiseGap = self.cruise_hud.gap_level
      ret.blockPcmEnable = self.block_hud_enable
    else:
      ret.cruiseState.enabled = cp.vl["CruiseInfo"]["CruiseOn"] == 1
      ret.cruiseState.speed = ret.vEgoRaw
    ret.cruiseState.nonAdaptive = False
    ret.cruiseState.standstill = False

    #prev_lc_button = self.lc_button
    self.lc_button = bool(cp.vl["LKAS_BTN"]["LKAS_Btn_on"])
    if self.CP.flags & LandroverFlags.CRUISE_HUD_BENCH and self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS:
      self.lc_button = self.manual_lkas_on
    ret.cruiseState.available = self.lc_button
    if defender_acc_linked(self.CP):
      # Like other LCA-button platforms, availability is not the button's ON bit.
      ret.cruiseState.available = (self.cruise_hud.transport_valid and self.linked_lkas_state is not None and
                                   len(self.linked_lkas_events) <= 2)

    MadsCarState.update_mads(self, ret, can_parsers)
    if defender_acc_linked(self.CP):
      ret.buttonEvents = self.linked_lkas_events if ret.cruiseState.available else []

    return ret, ret_sp

  def get_can_parser_defender(self, CP):
    dbc_name = DBC[CP.carFingerprint][Bus.pt]
    parsers = {Bus.pt: CANParser(dbc_name, [], CanBus.UNDERBODY)}
    if CP.flags & LandroverFlags.CRUISE_HUD_BENCH:
      parsers[Bus.adas] = CANParser(dbc_name, [(cruise_hud.MESSAGE, cruise_hud.FREQUENCY_HZ)], cruise_hud.BUS)
    return parsers

  def get_can_parsers(self, CP, CP_SP):
    if CP.flags & LandroverFlags.FLEXRAY_HARNESS:
      return self.get_can_parser_defender(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus.UNDERBODY),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [("LKAS_RUN", 25)], CanBus.CAM)
    }
