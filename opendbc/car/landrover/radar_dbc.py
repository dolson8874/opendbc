from binascii import crc_hqx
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

  def integrity_error(self, payloads: dict[int, bytes]) -> tuple[str, int | None] | None:
    """Observed publication CRC/echo rules; this is not sensor authentication."""
    header = (0x190, 0x191, 0x193, 0x192, 0x194, 0x195)
    tail = payloads[0x196]
    if crc_hqx(b''.join(payloads[a] for a in header) + tail[:4], 0xffff) != int.from_bytes(tail[4:6], 'little'):
      return 'HEADER_CRC', None
    occupied = 0
    for slot, members in enumerate(self.slots):
      last = payloads[members[5]]
      if crc_hqx(b''.join(payloads[a] for a in members[:5]) + last[:6], 0xffff) != int.from_bytes(last[6:8], 'little'):
        return 'SLOT_CRC', slot
      if last[5] != tail[3]:
        return 'PUBLICATION_ECHO', slot
      occupied += bool((int.from_bytes(payloads[members[4]], 'little') >> 20) & 63)
    if payloads[self.scan_header][7] != occupied:
      return 'SLOT_INDEX_COUNT', None
    return None
