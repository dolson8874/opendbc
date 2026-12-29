"""Immutable, short-lived byte requests; the single car controller owns TX."""
from dataclasses import dataclass

from opendbc.car.landrover.warning_byte_trial import ByteTrial


@dataclass(frozen=True)
class ByteRequest:
  trial: ByteTrial | None
  token: int
  created_ns: int
  valid_until_ns: int

  def __post_init__(self):
    if (type(self.token) is not int or not 0 <= self.token <= 255
        or (self.trial is None and self.token != 0)
        or (self.trial is not None and (not isinstance(self.trial, ByteTrial) or self.token == 0))
        or type(self.created_ns) is not int or type(self.valid_until_ns) is not int
        or not 0 <= self.created_ns < self.valid_until_ns <= self.created_ns + 100_000_000):
      raise ValueError('invalid_byte_request')


@dataclass(frozen=True)
class VehicleTrialCommands:
  hud: object | None
  byte: ByteRequest
