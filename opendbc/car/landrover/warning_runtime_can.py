"""Versioned warning fields in the existing HUD packet; no additional sender."""
from dataclasses import dataclass

BUILD11 = (2, 0, 0, 11)
BUILD11_IMAGE_SHA256 = 'c6aa064a5620a2824a19e025099f228110d3d92e11fb33699d07a04d27e6e297'
BUILD13 = (2, 0, 0, 13)
BUILD13_IMAGE_SHA256 = 'f34ca0ca753477c064fb201e40e6cf7f9c7e9d2e97e17a40095b82470646c77f'
BUILD14 = (2, 0, 0, 14)
BUILD15 = (2, 0, 0, 15)
BOUND_NS = 2_000_000_000  # C1/audio profile only; ADAS uses its independent heartbeat lease.


def supported(identity):
  return (type(identity) is tuple and all(type(n) is int for n in identity)
          and identity in (BUILD13, BUILD14, BUILD15))


def extended_supported(identity):
  return supported(identity) and identity == BUILD15


def warning_command(warning, token, identity, *, start_sound):
  """Encode semantic policy using the exact firmware contract, not model names."""
  from opendbc.car.landrover.warning_runtime import Sound
  if not supported(identity) or type(start_sound) is not bool:
    raise ValueError('unsupported_warning_profile')
  if warning.display not in ('M70', 'M120'):
    raise ValueError('unsupported_warning_display')
  if extended_supported(identity):
    profiles = {Sound.NONE: 0, Sound.A_ONCE: 1, Sound.A_LONG: 2, Sound.B_SHORT: 1, Sound.B_LONG: 2}
    kind = 0x31 if warning.display == 'M120' else 0x30
    if (warning.sound in (Sound.B_SHORT, Sound.B_LONG)) != (kind == 0x31) and warning.sound != Sound.NONE:
      raise ValueError('warning_sound_display_mismatch')
  else:
    if warning.display != 'M70':
      raise ValueError('unsupported_warning_display')
    profiles = {Sound.NONE: 0, Sound.A_ONCE: 1, Sound.A_THREE: 2, Sound.A_REPEAT_BOUNDED: 3}
    kind = 0x30
  if warning.sound not in profiles:
    raise ValueError('unsupported_warning_sound')
  audio = profiles[warning.sound]
  return RuntimeCommand(kind, token, show=True, audio=audio if start_sound else 0,
                        level=warning.event != 'belowSteerSpeed')


@dataclass(frozen=True)
class RuntimeCommand:
  kind: int
  token: int
  show: bool = False
  audio: int = 0
  level: bool = False
  hold: bool = False

  def __post_init__(self):
    if (type(self.kind) is not int or self.kind not in (0x21, 0x22, 0x30, 0x31, 0x40)
        or type(self.token) is not int or not 0 <= self.token <= 255
        or type(self.audio) is not int or not 0 <= self.audio <= 3
        or type(self.show) is not bool or type(self.level) is not bool or type(self.hold) is not bool
        or self.hold != (self.kind == 0x40)
        or (self.kind not in (0x30, 0x31) and (self.show or self.audio or self.level))):
      raise ValueError('invalid_warning_runtime_command')

  def dbc_values(self):
    return {'WARNING_TEST_COMMAND': self.kind, 'WARNING_TEST_REQUEST': self.token,
            'WARNING_RUNTIME_ARM': 1, 'WARNING_RUNTIME_SHOW': int(self.show or self.hold),
            'WARNING_RUNTIME_AUDIO': self.audio, 'WARNING_RUNTIME_LEVEL': int(self.level)}
