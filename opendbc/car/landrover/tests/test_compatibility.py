import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.values import CAR, CarControllerParams, LandroverFlags


class TestMasterCompatibility(unittest.TestCase):
  def get_interface(self):
    cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
    cp_sp = CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023)
    return CarInterface(cp, cp_sp)

  def test_vehicle_limits_and_distinct_safety_ids(self):
    ci = self.get_interface()
    self.assertEqual(int(structs.CarParams.SafetyModel.byd), 35)
    self.assertEqual(int(structs.CarParams.SafetyModel.landrover), 39)
    self.assertEqual(ci.CP.safetyConfigs[0].safetyModel, structs.CarParams.SafetyModel.landrover)
    self.assertAlmostEqual(ci.CP.wheelbase, 3.022, places=6)
    self.assertEqual(ci.CP.steerRatio, 19)
    self.assertEqual(CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX, 360)
    self.assertEqual(CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE, 5)
    self.assertAlmostEqual(CarControllerParams.ANGLE_LIMITS.MAX_LATERAL_ACCEL, 3.5886)
    self.assertAlmostEqual(CarControllerParams.ANGLE_LIMITS.MAX_LATERAL_JERK, 3.5886)

  def test_rr2017_gas_override_requires_active_mads_and_valid_can(self):
    car = CAR.RANGEROVER_VOGUE_2017
    for lat_active, mads_active, can_valid, expect_torque in (
      (True, True, True, True), (False, True, True, False),
      (True, False, True, False), (True, True, False, False),
    ):
      with self.subTest(lat_active=lat_active, mads_active=mads_active, can_valid=can_valid):
        cp = CarInterface.get_non_essential_params(car)
        cp.safetyConfigs[0].safetyParam |= LandroverFlags.RR2017_MADS.value
        ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, car))
        ci.CS.out = structs.CarState(canValid=can_valid, gasPressed=True).as_reader()
        cc = structs.CarControl(latActive=lat_active)
        cc.actuators.torque = 0.5
        cc_sp = structs.CarControlSP()
        cc_sp.mads.available = cc_sp.mads.enabled = cc_sp.mads.active = mads_active
        _, first = ci.apply(cc.as_reader(), cc_sp, 0)
        neutral = next(msg for msg in first if msg.address == 0x28F)
        ci.update([(1_000_000, [(neutral.address, neutral.dat, 128)])])
        ci.CS.out = structs.CarState(canValid=can_valid, gasPressed=True).as_reader()
        for tick in range(1, 5):
          actuators, sends = ci.apply(cc.as_reader(), cc_sp, tick * 10_000_000)
        frame = next(msg for msg in sends if msg.address == 0x28F)
        torque = 1024 - (int.from_bytes(frame.dat[3:5], 'big') & 0x7FF)
        self.assertEqual(torque, actuators.torqueOutputCan)
        self.assertEqual(torque > 0, expect_torque)

  def test_rr2017_rejected_missing_and_delayed_tx_feedback(self):
    car = CAR.RANGEROVER_VOGUE_2017
    cp = CarInterface.get_non_essential_params(car)
    cp.safetyConfigs[0].safetyParam |= LandroverFlags.RR2017_MADS.value
    ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, car))
    cc = structs.CarControl(latActive=True)
    cc.actuators.torque = 0.8
    sp = structs.CarControlSP()
    sp.mads.enabled = sp.mads.active = sp.mads.available = True

    previous = None
    for frame, feedback, expected_nonzero in (
      (0, None, False), (4, 128, True), (8, 192, False), (12, None, False),
      (16, 2, False), (20, 128, True), (24, None, False), (28, 128, True), (32, "old", False),
    ):
      if feedback is not None:
        stamp = (frame - 3) * 10_000_000
        payload = previous.dat if feedback != "old" else previous.dat[:3] + bytes([previous.dat[3] ^ 8]) + previous.dat[4:]
        ci.update([(stamp, [(previous.address, payload, 128 if feedback == "old" else feedback)])])
      ci.CS.out = structs.CarState(canValid=True).as_reader()
      for tick in range(max(frame - 3, 0), frame + 1):
        _, sends = ci.apply(cc.as_reader(), sp, tick * 10_000_000)
      previous = next(msg for msg in sends if msg.address == 0x28F)
      torque = 1024 - (int.from_bytes(previous.dat[3:5], 'big') & 0x7FF)
      self.assertEqual(torque > 0, expected_nonzero)
      self.assertLessEqual(torque, 12)

    # A late echo must not start a ramp after a gap in card processing.
    ci.update([(400_000_000, [(previous.address, previous.dat, 128)])])
    for tick in range(4):
      _, sends = ci.apply(cc.as_reader(), sp, 410_000_000 + tick * 10_000_000)
    neutral = next(msg for msg in sends if msg.address == 0x28F)
    self.assertEqual(int.from_bytes(neutral.dat[3:5], 'big') & 0x7FF, 1024)

  def test_packed_brake_and_blindspot_signals_survive_schema_migration(self):
    ci = self.get_interface()
    ci.update([])  # Register the signals used by the lazy CAN parser.
    packer = CANPacker("landrover_defender_2023")
    messages = [
      packer.make_can_msg("Info02", 0, {"BrakePedalPos": 37}),
      packer.make_can_msg("StopAndGo", 0, {"BrakeDriver": 1}),
      packer.make_can_msg("BlindSpot", 0, {"LeftBS": 4, "RightBS": 0}),
    ]
    state, _ = ci.update([(1_000_000_000, messages)])
    self.assertTrue(state.brakePressed)
    self.assertTrue(state.leftBlindspot)
    self.assertFalse(state.rightBlindspot)
    with structs.CarState.from_bytes(state.to_bytes()) as restored:
      self.assertEqual(restored.deprecated.brake, 37)

  def test_defender_driver_torque_polarity(self):
    ci = self.get_interface()
    ci.update([])
    timestamp = 1_000_000_000
    for magnitude, flags, expected in ((70, 0x00, 70), (70, 0x40, -70), (128, 0x80, 128),
                                       (128, 0xC0, -128), (40, 0x40, -40), (0, 0x40, 0)):
      with self.subTest(magnitude=magnitude, flags=flags):
        for counter in range(10):
          timestamp += 20_000_000
          frame = (0x2E, bytes((0, flags | counter, 0, magnitude)), 0)
          state, _ = ci.update([(timestamp, [frame])])
        self.assertEqual(state.steeringTorque, expected)
        self.assertEqual(state.steeringPressed, magnitude > 40)

  def test_defender_steering_rate_uses_separate_direction_bit(self):
    ci = self.get_interface()
    state, _ = ci.update([])
    self.assertEqual(state.steeringRateDeg, 0)
    for counter, (magnitude, flags, expected) in enumerate(
      ((64, 0x00, 256), (64, 0x04, -256), (255, 0x80, 1020), (255, 0x84, -1020), (0, 0x04, 0)),
      start=1,
    ):
      with self.subTest(magnitude=magnitude, flags=flags):
        frame = (0x56, bytes((0, counter, flags, 0x1E, 0xC8, magnitude, 0, 0)), 0)
        state, _ = ci.update([(1_000_000_000 + counter * 10_000_000, [frame])])
        self.assertEqual(state.steeringAngleDeg, 8)
        self.assertEqual(state.steeringRateDeg, expected)

  def test_yaw_rate_estimate_from_defender_can(self):
    packer = CANPacker("landrover_defender_2023")
    for speed_kph, angle_deg, gear, yaw_rad_s in (
      (72, 8, 3, 0.03980),
      (72, -8, 3, -0.03980),
      (18, 8, 3, 0.01199),
      (18, 8, 1, -0.01199),
      (0, 45, 3, 0.0),
    ):
      with self.subTest(speed=speed_kph, angle=angle_deg, gear=gear):
        ci = self.get_interface()
        ci.update([])  # Register the signals used by the lazy CAN parser.
        wheel_speeds = {"SpeedLeft": speed_kph, "SpeedRight": speed_kph}
        messages = [
          packer.make_can_msg("WheelSpeedFront", 0, wheel_speeds),
          packer.make_can_msg("WheelSpeedRear", 0, wheel_speeds),
          packer.make_can_msg("SWM_Angle", 0, {"SteerAngle": angle_deg}),
          packer.make_can_msg("GearPRND", 0, {"PRND": gear}),
        ]
        state, _ = ci.update([(1_000_000_000, messages)])
        self.assertAlmostEqual(state.yawRate, yaw_rad_s, places=5)
