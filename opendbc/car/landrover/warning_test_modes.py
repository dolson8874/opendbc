"""Warning menu identities, shared with offline fixtures; not wire opcodes.

Exact build6 supports M70; exact build10 is the twelve-mode counter trial.
Retired build7/build9 identities remain recognizable for raw-capture policy,
without granting permission to execute a retired warning trial.
Registration does not establish board or vehicle validation.
"""
from enum import Enum
from functools import cache


class Mode(str, Enum):
  HANDS_DISPLAY = 'hands_display'
  COMMON_ONLY = 'common_only'
  HANDS_KIND = 'hands_kind'
  COMMON_HANDS = 'common_hands'
  HANDS_FULL = 'hands_full'
  FRONT_DISPLAY = 'front_display'
  FRONT_KIND = 'front_kind'
  COMMON_FRONT = 'common_front'
  FRONT_FULL = 'front_full'
  HANDS_END_WITH_M94 = 'hands_end_with_m94'
  HANDS_END_WITHOUT_M94 = 'hands_end_without_m94'
  CLEAR_ONLY = 'clear_only'
  HUD_WARN_ICON2 = 'hud_warn_icon2'
  HUD_WARN_ICON = 'hud_warn_icon'


# A menu/PC fixture entry is not a wire assignment. Internal FPGA modes 13/14
# already serve cleanup; no external opcode or supporting identity is agreed.
PENDING_MODES = (Mode.HUD_WARN_ICON2, Mode.HUD_WARN_ICON)
BUILD10_MODES = tuple(mode for mode in Mode if mode not in PENDING_MODES)


def build6_mode_supported(mode):
  return Mode(mode) == Mode.HANDS_DISPLAY


BUILD6 = (2, 0, 0, 6)
BUILD7_TRIAL = (2, 0, 0, 7)
BUILD9_LEGACY = (2, 0, 0, 9)
BUILD10_TRIAL = (2, 0, 0, 10)
TRIAL_FIRMWARE = frozenset((BUILD10_TRIAL,))


def firmware_key(value):
  if not isinstance(value, (tuple, list)) or len(value) != 4:
    return None
  if any(type(n) is not int or not 0 <= n <= (255 if i < 3 else 0xffffffff) for i, n in enumerate(value)):
    return None
  return tuple(value)


def supported_modes(firmware):
  key = firmware_key(firmware)
  if key in TRIAL_FIRMWARE:
    return BUILD10_MODES
  return (Mode.HANDS_DISPLAY,) if key == BUILD6 else ()


def raw_logging_supported(firmware):
  """Exact profile evidence only; unknown is not permission to undo a pause."""
  key = firmware_key(firmware)
  if key == BUILD7_TRIAL:
    return False
  return True if key in ((2, 0, 0, 5), BUILD6, BUILD9_LEGACY, BUILD10_TRIAL, (2, 0, 0, 11), (2, 0, 0, 13), (2, 0, 0, 14)) else None


def mode_supported(mode, firmware):
  return Mode(mode) in supported_modes(firmware)


@cache
def wire_operations():
  # Values live in the vehicle DBC; this is a mode-name adapter only.
  from opendbc.can import CANDefine
  values = CANDefine('landrover_defender_2023').dv['HUD_OP_TO_FLEXRAY']['WARNING_TEST_COMMAND']
  names = {label: number for number, label in values.items()}
  labels = (
    'FORMAT1_HANDS_WARNING_TEST', 'FORMAT1_COMMON_ONLY', 'FORMAT1_HANDS_KIND',
    'FORMAT1_COMMON_HANDS', 'FORMAT1_HANDS_FULL', 'FORMAT1_FRONT_DISPLAY',
    'FORMAT1_FRONT_KIND', 'FORMAT1_COMMON_FRONT', 'FORMAT1_FRONT_FULL',
    'FORMAT1_HANDS_END_WITH_M94', 'FORMAT1_HANDS_END_WITHOUT_M94', 'FORMAT1_CLEAR_ONLY',
  )
  return {mode: names[label] for mode, label in zip(BUILD10_MODES, labels, strict=True)}


def operation_for_mode(mode):
  selected = Mode(mode)
  if selected not in wire_operations():
    raise ValueError('FPGA wire operation not assigned')
  return wire_operations()[selected]
