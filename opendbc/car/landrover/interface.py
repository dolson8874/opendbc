import os
import time

import numpy as np

from opendbc.car import get_safety_config, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.landrover.carcontroller import CarController
from opendbc.car.landrover.carstate import CarState
from opendbc.car.landrover.diagnostic_query import get_fw_query_policy
from opendbc.car.landrover.radar_interface import RadarInterface
from opendbc.car.landrover.rr2017_cruise import RR2017StockCruise, rr2017_can_time_ns, rr2017_cluster_set_speed_kph
from opendbc.car.landrover.values import CAR, LandroverFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface
  get_fw_query_policy = staticmethod(get_fw_query_policy)

  def __init__(self, CP, CP_SP):
    super().__init__(CP, CP_SP)
    self.stock_cruise = RR2017StockCruise() if CP.flags & LandroverFlags.RANGE_ROVER_2017 else None

  def update(self, can_packets):
    use_cruise_hud = bool(self.CP.flags & LandroverFlags.CRUISE_HUD_BENCH)
    if use_cruise_hud:
      now_ns = can_packets[-1][0] if 'REPLAY' in os.environ and can_packets else time.monotonic_ns()
      self.CS.update_cruise_hud(can_packets, now_ns)
    if self.CP.flags & LandroverFlags.RANGE_ROVER_2017:
      self.CC.update_rr_tx_feedback(can_packets)
    state, state_sp = super().update(can_packets)
    if use_cruise_hud:
      # The generic parser checks message presence. HUD transport checks CRC, counter and freshness.
      state.canValid = state.canValid and self.CS.cruise_hud.transport_valid
    if self.stock_cruise is not None:
      now_ns = can_packets[-1][0] if 'REPLAY' in os.environ and can_packets else rr2017_can_time_ns()
      self.stock_cruise.mads_cancel_release = bool(self.CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ENABLE_MADS)
      state_sp.stockCruiseSetSpeedKph, state_sp.stockCruiseGap = self.stock_cruise.update(
        can_packets, now_ns, can_valid=state.canValid, cruise_active=state.cruiseState.enabled, brake_pressed=state.brakePressed)
      # Keep the decoded target separate from the legacy cluster display correction.
      set_speed = state_sp.stockCruiseSetSpeedKph if state.canValid and state.cruiseState.enabled else 0.0
      state.cruiseState.speed = set_speed * CV.KPH_TO_MS
      state.cruiseState.speedCluster = rr2017_cluster_set_speed_kph(set_speed) * CV.KPH_TO_MS
      state_sp.stockCruiseStandby = self.stock_cruise.standby
      if self.stock_cruise.lkas_release_requested:
        state.buttonEvents = [*state.buttonEvents, structs.CarState.ButtonEvent(type=structs.CarState.ButtonEvent.Type.lkas, pressed=True)]
    return state, state_sp

  def torque_kp_schedule(self, speeds: list[float], gains: list[float]) -> tuple[list[float], list[float]]:
    if not self.CP.flags & LandroverFlags.RANGE_ROVER_2017:
      return super().torque_kp_schedule(speeds, gains)

    # Keep the stock gain through 72 km/h and reduce it by 10% from 90 km/h.
    speeds_rr = [*speeds[:-1], 20., 25., speeds[-1]]
    gains_rr = np.interp(speeds_rr, speeds, gains)
    gains_rr[-2:] *= 0.90
    return speeds_rr, gains_rr.tolist()

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "landrover"

    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 0.5

    ret.radarUnavailable = True
    ret.alphaLongitudinalAvailable = not ret.radarUnavailable

    if alpha_long:
      ret.openpilotLongitudinalControl = True

    ret.openpilotLongitudinalControl = alpha_long and ret.alphaLongitudinalAvailable
    ret.pcmCruise = not ret.openpilotLongitudinalControl

    ret.steerControlType = structs.CarParams.SteerControlType.torque

    if ret.centerToFront == 0:
      ret.centerToFront = ret.wheelbase * 0.4

    if candidate == CAR.RANGEROVER_VOGUE_2017:
      ret.flags |= int(LandroverFlags.RANGE_ROVER_2017)
      ret.alphaLongitudinalAvailable = False
      ret.openpilotLongitudinalControl = False
      ret.pcmCruise = True
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)
      ret.steerActuatorDelay = 0.11
      ret.steerLimitTimer = 0.4
      ret.deprecated.enableBsm = True

    elif candidate in (CAR.LANDROVER_DEFENDER_2023):
      ret.steerControlType = structs.CarParams.SteerControlType.angle
      ret.deprecated.enableBsm = True

    if ret.flags & LandroverFlags.FLEXRAY_HARNESS and os.environ.get('LANDROVER_CRUISE_HUD_BENCH') != '0':
      ret.flags |= int(LandroverFlags.CRUISE_HUD_BENCH)
    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.landrover, ret.flags)]

    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:

    stock_cp.deprecated.enableBsm = True
    stock_cp.radarUnavailable = candidate == CAR.RANGEROVER_VOGUE_2017

    return ret
