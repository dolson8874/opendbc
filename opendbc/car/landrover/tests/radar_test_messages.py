"""Synthetic radar publications. No production CRC function is reused."""


def crc16(data):
  value = 0xffff
  for byte in data:
    value ^= byte << 8
    for _ in range(8):
      value = ((value << 1) ^ (0x1021 if value & 0x8000 else 0)) & 0xffff
  return value


def seal_frames(frames, sequence):
  data = {address: bytearray(payload) for address, payload, _ in frames}
  count = 0
  data[0x196][3] = sequence & 255
  for slot in range(40):
    addresses = [0x200 + slot * 16 + member for member in range(6)]
    count += bool((int.from_bytes(data[addresses[4]], 'little') >> 20) & 63)
    last = data[addresses[-1]]
    last[5] = sequence & 255
    body = b''.join(data[a] for a in addresses[:5]) + last[:6]
    last[6:8] = crc16(body).to_bytes(2, 'little')
  data[0x190][7] = count
  body = b''.join(data[a] for a in (0x190, 0x191, 0x193, 0x192, 0x194, 0x195)) + data[0x196][:4]
  data[0x196][4:6] = crc16(body).to_bytes(2, 'little')
  return [(address, bytes(data[address]), source) for address, _, source in frames]
