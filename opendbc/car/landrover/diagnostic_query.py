from opendbc.car.fw_query_definitions import DiagnosticQueryPolicy
from opendbc.car.landrover.values import CAR


def get_fw_query_policy(candidate: str) -> DiagnosticQueryPolicy:
  # Defender's FPGA uses normal CAN1. DOS OBD multiplexing reroutes its physical pins.
  # A past automatic fingerprint is not evidence of the currently connected vehicle.
  if candidate == CAR.LANDROVER_DEFENDER_2023:
    return DiagnosticQueryPolicy(blocked_buses=frozenset({1}), obd_multiplexing=False)
  return DiagnosticQueryPolicy()
