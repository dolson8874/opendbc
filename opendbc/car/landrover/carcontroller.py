from opendbc.can.packer import CANPacker
from opendbc.car.can_definitions import CanData
from opendbc.car import Bus
from opendbc.car.lateral import apply_steer_angle_limits_vm, apply_driver_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.landrover.landrovercan import create_lkas_command_defender, create_hud_command_defender, create_rr_lkas_command, create_lkas_hud
from opendbc.car.landrover.values import CarControllerParams, LandroverFlags, STATIC_MSGS, defender_acc_linked, rr2017_gas_disengages
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.sunnypilot.car.landrover.mads import MadsCarController


RR_TX_ECHO_TIMEOUT_NS = 80_000_000  # Two 25 Hz steering periods.


def process_hud_alert_rr(enabled, active, leftBs, rightBs, hud_control, counter):
  #sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))
  sys_warning =0

  # initialize to no line visible
  # TODO: this is not accurate for all cars
  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:  # HUD alert only display when LKAS status is active
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  # initialize to no warnings
  # 0: off, 1:green, 2:red, 3:white
  left_lane_warning = 0
  right_lane_warning = 0

  if active:
    left_lane_warning = 1
    right_lane_warning = 1
  else:
    left_lane_warning = 3
    right_lane_warning = 3

  if leftBs:
    left_lane_warning = 2

  if rightBs:
    right_lane_warning = 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


def process_hud(enabled, active, leftBs, rightBs, hud_control):
  # 0: off, 1:green, 2:red, 3:white
  left_lane_warning = 0
  right_lane_warning = 0

  if enabled:
    left_lane_warning = 3
    right_lane_warning = 3

    if active:
      left_lane_warning = 1
      right_lane_warning = 1

    if hud_control.leftLaneDepart:
      left_lane_warning = 3

    if hud_control.rightLaneDepart:
      right_lane_warning = 3

  if leftBs:
    left_lane_warning = 4 + 2

  if rightBs:
    right_lane_warning = 4 + 2

  return left_lane_warning, right_lane_warning


class CarController(CarControllerBase, MadsCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    MadsCarController.__init__(self)

    self.params = CarControllerParams(CP)
    self.apply_torque_last = 0
    self.apply_angle_last = 0

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.lkascnt = 0
    self.lrflag = 0
    self.main_on_last = False
    self.rr_acc_was_active = False
    self.rr_gas_was_pressed = False
    self.rr_lat_allowed = False
    self.rr_last_tx_data = None
    self.rr_last_tx_ns = 0
    self.rr_tx_accepted = False
    self.warning_test = None
    self.warning_test_until = 0
    self.byte_test = None
    self.byte_test_codec = None
    self.byte_test_counter = 0

    # Vehicle model used for lateral limiting
    self.VM = VehicleModel(CP)

  def set_warning_test(self, command, now_ns):
    from opendbc.car.landrover.oem_warning_test import WarningTestCommand
    from opendbc.car.landrover.warning_runtime_can import RuntimeCommand
    from opendbc.car.landrover.warning_byte_can import VehicleTrialCommands, ByteRequest
    self.byte_test = None
    if isinstance(command, VehicleTrialCommands):
      request = command.byte
      if isinstance(request, ByteRequest) and request.created_ns <= now_ns < request.valid_until_ns:
        self.byte_test = request
      command = command.hud
    self.warning_test = command if isinstance(command, (WarningTestCommand, RuntimeCommand)) else None
    self.warning_test_until = now_ns + 100_000_000

  def update_rr_tx_feedback(self, can_packets):
    # pandad tags successful bus-0 TX with 128 and safety rejections with 192.
    # Match the complete command (including its counter), never the stock camera frame.
    if self.rr_last_tx_data is not None:
      for stamp, frames in can_packets:
        if not 0 <= stamp - self.rr_last_tx_ns < RR_TX_ECHO_TIMEOUT_NS:
          continue
        for address, data, bus in frames:
          if address == 0x28F and bus in (128, 192) and data == self.rr_last_tx_data:
            self.rr_tx_accepted = bus == 128
            self.rr_last_tx_data = None
            return

  def update(self, CC, CC_SP, CS, now_nanos):
    MadsCarController.update(self, CC, CC_SP, CS)
    actuators = CC.actuators
    hud_control = CC.hudControl

    rr = bool(self.CP.flags & LandroverFlags.RANGE_ROVER_2017)
    if self.mads.enable_mads:
      main_on = self.mads.paused or CC.latActive
    else:
      main_on = CS.out.cruiseState.available if rr else CS.out.cruiseState.enabled

    # Steering Torque
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    lat_active = CC.latActive
    if rr and any(config.safetyParam & LandroverFlags.RR2017_MADS for config in self.CP.safetyConfigs):
      lat_active = CC.latActive and CC_SP.mads.active and CS.out.canValid
    elif rr:
      # Stock lateral control must follow ACC. The active Panda profile determines the gas policy.
      stock_active = CS.out.cruiseState.enabled
      gas_blocks = rr2017_gas_disengages(self.CP.safetyConfigs, CS.out.gasPressed, self.rr_gas_was_pressed)
      self.rr_gas_was_pressed = CS.out.gasPressed
      if not stock_active or CS.out.brakePressed or gas_blocks or not CS.out.canValid:
        self.rr_lat_allowed = False
      elif not self.rr_acc_was_active:
        self.rr_lat_allowed = True
      self.rr_acc_was_active = stock_active
      lat_active = CC.latActive and self.rr_lat_allowed
    if defender_acc_linked(self.CP):
      disengage = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.MADS_DISENGAGE_LATERAL_ON_BRAKE)
      pause = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.MADS_PAUSE_LATERAL_ON_BRAKE)
      braking = CS.out.brakePressed or CS.out.regenBraking
      linked_available = CC_SP.mads.available and CS.out.canValid and CS.out.cruiseState.available
      lat_active = (lat_active and CC_SP.mads.available and CC_SP.mads.active and CS.out.canValid and
                    linked_available and (not (disengage or pause) or not braking))
      # HUD standby is independent of torque authorization below minSteerSpeed.
      main_on = linked_available and CC_SP.mads.enabled
    if not lat_active:
      apply_torque = 0

    self.apply_torque_last = apply_torque

    can_sends = []

    if rr:

      if CS.out.leftBlinker or CS.out.rightBlinker:
        apply_torque = 0
        self.apply_torque_last = 0

      for addr, bus, period, payload in STATIC_MSGS:
        if self.frame % period == 2:
          can_sends.append(CanData(addr, payload, bus))

      if self.frame % self.params.STEER_STEP == 0:
        # No new ramp step until Panda returns the previous command. An absent
        # or rejected echo requires a confirmed neutral before restarting at zero.
        if not self.rr_tx_accepted or not 0 <= now_nanos - self.rr_last_tx_ns < RR_TX_ECHO_TIMEOUT_NS:
          apply_torque = self.apply_torque_last = 0
        command = create_rr_lkas_command(self.lkascnt, apply_torque)
        can_sends.append(command)
        self.rr_last_tx_data = command.dat
        self.rr_last_tx_ns = now_nanos
        self.rr_tx_accepted = False
        self.lkascnt += 1

      # LaneInfo
      if (self.frame % 8 == 0):  # 8hz
        sys_warning, sys_state, left_lane, right_lane = process_hud_alert_rr(
          main_on, lat_active, CS.out.leftBlindspot, CS.out.rightBlindspot, hud_control, self.frame
          )

        if left_lane == 2 and right_lane == 2:
          if self.lrflag ==0:
            left_lane = 0
            self.lrflag = 1
          else:
            right_lane = 0
            self.lrflag = 0

        can_sends.append(
          create_lkas_hud(
             self.packer,
             left_lane,
             right_lane
             ))

    elif self.CP.flags & LandroverFlags.FLEXRAY_HARNESS:
      # FLEXRAY_HARNESS
      if self.frame % 2 == 0:
        # Angular rate limit based on speed
        self.apply_angle_last = \
          apply_steer_angle_limits_vm(actuators.steeringAngleDeg,
             self.apply_angle_last, CS.out.vEgoRaw,
             CS.out.steeringAngleDeg, lat_active,
             CarControllerParams, self.VM)

        # LKAS msg
        can_sends.append(
          create_lkas_command_defender(
             self.packer,
             main_on, lat_active,
             self.apply_angle_last,
             self.lkascnt,
             ))
        self.lkascnt += 1

      if self.frame % 4 == 0:
        # HUD control
        left_lane, right_lane = process_hud(main_on, lat_active, CS.out.leftBlindspot, CS.out.rightBlindspot, hud_control)
        warning_test = self.warning_test if 0 <= now_nanos < self.warning_test_until else None
        # HUD msg
        can_sends.append(
            create_hud_command_defender(
            self.packer,
            main_on, lat_active,
            self.frame % 255,
            left_lane, right_lane,
            warning_test=warning_test, warning_test_supported=warning_test is not None))
        if self.byte_test is not None and self.byte_test.created_ns <= now_nanos < self.byte_test.valid_until_ns:
          if self.byte_test_codec is None:
            from opendbc.car.landrover.warning_byte_wire import ByteWireCodec
            self.byte_test_codec = ByteWireCodec(self.packer, 'WARNING_BYTE_COMMAND')
          addr, data, bus = self.byte_test_codec.encode(counter=self.byte_test_counter,
                                                       trial=self.byte_test.trial, token=self.byte_test.token)
          can_sends.append(CanData(addr, data, bus))
          self.byte_test_counter = (self.byte_test_counter + 1) % 256

    new_actuators = actuators.as_builder()
    new_actuators.steeringAngleDeg = self.apply_angle_last
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque

    self.frame += 1

    return new_actuators, can_sends
