"""Build11 successor fields in the existing HUD packet; no additional sender."""
from dataclasses import dataclass

BUILD11 = (2, 0, 0, 11)
BUILD11_IMAGE_SHA256 = 'c6aa064a5620a2824a19e025099f228110d3d92e11fb33699d07a04d27e6e297'
BOUND_NS = 2_000_000_000  # Explicit build11 trial profile, not physical tone length.


def supported(identity):
  return type(identity) is tuple and identity == BUILD11


@dataclass(frozen=True)
class RuntimeCommand:
  kind: int
  token: int
  show: bool = False
  audio: int = 0
  level: bool = False

  def __post_init__(self):
    if (type(self.kind) is not int or self.kind not in (0x21, 0x22, 0x30)
        or type(self.token) is not int or not 0 <= self.token <= 255
        or type(self.audio) is not int or not 0 <= self.audio <= 3
        or type(self.show) is not bool or type(self.level) is not bool
        or (self.kind != 0x30 and (self.show or self.audio or self.level))):
      raise ValueError('invalid_build11_command')

  def dbc_values(self):
    return {'WARNING_TEST_COMMAND': self.kind, 'WARNING_TEST_REQUEST': self.token,
            'WARNING_RUNTIME_ARM': 1, 'WARNING_RUNTIME_SHOW': int(self.show),
            'WARNING_RUNTIME_AUDIO': self.audio, 'WARNING_RUNTIME_LEVEL': int(self.level)}
