from binascii import crc_hqx
from pathlib import Path
from typing import NamedTuple

from opendbc import DBC_PATH
from opendbc.can.dbc import DBC
from opendbc.car.landrover.values import CanBus


RADAR_BUS = CanBus.CAN2FLEXRAY
RADAR_SLOT_COUNT = 40


class SlotMetadata(NamedTuple):
  index_raw: int
  classification_raw: int
  reinitialized: bool


class RadarLayout:
  """DBC frame layout shared by the Defender radar decoder and observers."""

  def __init__(self, dbc_name: str):
    path = Path(DBC_PATH) / f"{dbc_name}.dbc"
    dbc = DBC(str(path) if path.is_file() else dbc_name)
    self.messages = dbc.addr_to_msg
    # The publication CRC uses this fixed protocol order, not address sorting.
    self.header_order = tuple(dbc.name_to_msg[name].address for name in
                              ("RadarHeader_190", "RadarHeader_191", "RadarHeader_193",
                               "RadarHeader_192", "RadarHeader_194", "RadarHeader_195"))
    self.scan_header = self.header_order[0]
    self.publication_tail = dbc.name_to_msg["RadarHeader_196"].address
    self.alignment_headers = tuple(dbc.name_to_msg[name].address for name in ("RadarHeader_191", "RadarHeader_194"))
    self.slots = tuple(
      tuple(dbc.name_to_msg[f"RadarSlot_{slot:02d}_M{member}"].address for member in range(6))
      for slot in range(RADAR_SLOT_COUNT)
    )

  def _raw(self, payloads: dict[int, bytes], address: int, signal: str) -> int:
    return self.messages[address].sigs[signal].get_raw_value(payloads[address])

  def publication_counter(self, payloads: dict[int, bytes]) -> int:
    return self._raw(payloads, self.publication_tail, "PUBLICATION_COUNTER_U8_RAW")

  def alignment_raw(self, payloads: dict[int, bytes]) -> tuple[int, int]:
    """Observed CCM-related codes; these are not calibrated angle signals."""
    return tuple(self._raw(payloads, address, signal) for address, signal in zip(
      self.alignment_headers, ("ALIGNMENT_Y_RAW", "ALIGNMENT_V_RAW"), strict=True))

  def slot_index(self, payloads: dict[int, bytes], slot: int) -> int:
    return self._raw(payloads, self.slots[slot][4], "SLOT_INDEX_RAW")

  def slot_metadata(self, payloads: dict[int, bytes], slot: int) -> SlotMetadata:
    """Observed display history patterns, not a physical target identity."""
    m0, m1, m2, m3, m4, _ = self.slots[slot]
    index = self.slot_index(payloads, slot)
    classification = self._raw(payloads, m4, "PATTERN_I16_U4_RAW")
    if index != slot + 1:
      return SlotMetadata(index, classification, False)
    reinitialized = (
      self._raw(payloads, m0, "PATTERN_I36_U28_RAW") == 0x1fdfc50 or
      (self._raw(payloads, m1, "PATTERN_I33_U8_RAW") == 127 and
       self._raw(payloads, m1, "PATTERN_I15_U10_RAW") in (100, 800) and
       self._raw(payloads, m2, "PATTERN_I8_U9_RAW") in (36, 367) and
       self._raw(payloads, m3, "PATTERN_I15_U8_RAW") == 0)
    )
    return SlotMetadata(index, classification, reinitialized)

  def integrity_error(self, payloads: dict[int, bytes]) -> tuple[str, int | None] | None:
    """Observed publication CRC/echo rules; this is not sensor authentication."""
    tail = payloads[self.publication_tail]
    # CRC input slices are framing rules; decoded fields use the DBC below.
    body = b''.join(payloads[a] for a in self.header_order) + tail[:4]
    if crc_hqx(body, 0xffff) != self._raw(payloads, self.publication_tail, "INTERNAL_CRC16_RAW"):
      return 'HEADER_CRC', None
    occupied = 0
    sequence = self.publication_counter(payloads)
    for slot, members in enumerate(self.slots):
      last = payloads[members[5]]
      body = b''.join(payloads[a] for a in members[:5]) + last[:6]
      if crc_hqx(body, 0xffff) != self._raw(payloads, members[5], "INTERNAL_CRC16_RAW"):
        return 'SLOT_CRC', slot
      if self._raw(payloads, members[5], "PUBLICATION_COUNTER_ECHO_RAW") != sequence:
        return 'PUBLICATION_ECHO', slot
      occupied += bool(self.slot_index(payloads, slot))
    if self._raw(payloads, self.scan_header, "NONZERO_SLOT_INDEX_COUNT_RAW") != occupied:
      return 'SLOT_INDEX_COUNT', None
    return None
