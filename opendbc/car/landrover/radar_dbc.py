from pathlib import Path

from opendbc import DBC_PATH
from opendbc.can.dbc import DBC
from opendbc.car.landrover.values import CanBus


RADAR_BUS = CanBus.CAN2FLEXRAY


class RadarLayout:
  """DBC frame layout shared by the Defender radar decoder and observers."""

  def __init__(self, dbc_name: str):
    path = Path(DBC_PATH) / f"{dbc_name}.dbc"
    dbc = DBC(str(path) if path.is_file() else dbc_name)
    self.messages = dbc.addr_to_msg
    self.scan_header = dbc.name_to_msg["RadarHeader_190"].address
    self.slots = tuple(
      tuple(dbc.name_to_msg[f"RadarSlot_{slot:02d}_M{member}"].address for member in range(6))
      for slot in range(40)
    )
