import pytest

from opendbc.car.can_definitions import CanData
from opendbc.car.landrover.gear_candidate import DISPLAY_TIMEOUT_NS, GearCandidateDecoder
from opendbc.car.landrover.interface import CarInterface
from opendbc.car.landrover.values import CAR


START = 1_000_000_000


@pytest.mark.parametrize('raw', range(16))
def test_candidate_raw_is_a_nibble_not_a_claim_of_engaged_gear(raw):
  decoder = GearCandidateDecoder()
  for neighbours in (0, (1 << 64) - 1):
    word = (neighbours & ~(15 << 52)) | (raw << 52)
    payload = word.to_bytes(8, 'little')
    decoder.update(START, [CanData(0x18d, payload, 0)])
    assert decoder.observation.candidate_raw == payload[6] >> 4 == raw
    assert decoder.observation.candidate_current(START)
  signal = decoder.candidate.sigs['GEAR_CODE_CANDIDATE_RAW']
  assert signal.factor == 1 and signal.offset == 0 and not signal.is_signed


@pytest.mark.parametrize('source', (1, 2, 4, 5, 6, 128))
def test_candidate_ignores_other_can_and_flexray_sources(source):
  decoder = GearCandidateDecoder()
  decoder.update(START, [CanData(0x18d, (4 << 52).to_bytes(8, 'little'), source)])
  assert decoder.observation.candidate_raw is None


@pytest.mark.parametrize('address,length', [(0x18c, 8), (0x18e, 8)] + [(0x18d, n) for n in (0, 6, 7, 9, 64)])
def test_unrelated_or_incorrect_length_does_not_refresh_candidate(address, length):
  decoder = GearCandidateDecoder()
  decoder.update(START, [CanData(0x18d, (4 << 52).to_bytes(8, 'little'), 0)])
  decoder.update(START + DISPLAY_TIMEOUT_NS, [CanData(address, bytes(length), 0)])
  assert decoder.observation.candidate_raw == 4
  assert not decoder.observation.candidate_current(START + DISPLAY_TIMEOUT_NS)


def selector(prnd, mode=4, code=0):
  data = bytearray(8)
  data[3], data[4], data[5] = mode, code, 0x80 | prnd
  return CanData(0x108, bytes(data), 0)


@pytest.mark.parametrize('frame,label', [
  (selector(0), 'P'), (selector(1), 'R'), (selector(2), 'N'), (selector(3), 'D'),
  (selector(3, 8, 0), 'S Auto'), (selector(3, 8, 16), 'S5'),
  (selector(3, 8, 33), 'S7'), (selector(3, 8, 34), 'S8'),
  (selector(3, 8, 3), None), (selector(3, 8, 0x40), None), (selector(3, 0), None),
])
def test_selector_is_independent_and_uses_the_existing_sport_context(frame, label):
  decoder = GearCandidateDecoder()
  decoder.update(START, [frame, CanData(0x18d, (4 << 52).to_bytes(8, 'little'), 0)])
  assert decoder.observation.selector == label
  assert decoder.observation.candidate_raw == 4


def test_candidate_and_selector_have_independent_expiry_and_no_future_samples():
  decoder = GearCandidateDecoder()
  assert decoder.observation.candidate_raw is None
  decoder.update(START, [CanData(0x18d, (4 << 52).to_bytes(8, 'little'), 0)])
  decoder.update(START + DISPLAY_TIMEOUT_NS, [selector(3, 8, 16)])
  observation = decoder.observation
  assert observation.selector_current(START + DISPLAY_TIMEOUT_NS)
  assert not observation.candidate_current(START + DISPLAY_TIMEOUT_NS)
  assert not observation.candidate_current(START - 1)
  decoder.update(START - 1, [CanData(0x18d, bytes(8), 0)])
  assert decoder.observation == observation


def test_adding_candidate_does_not_change_existing_driving_gear_definition():
  cp = CarInterface.get_non_essential_params(CAR.LANDROVER_DEFENDER_2023)
  ci = CarInterface(cp, CarInterface.get_non_essential_params_sp(cp, CAR.LANDROVER_DEFENDER_2023))
  ci.update([])
  for raw in (0, 4, 15):
    state, _ = ci.update([(START, [selector(3), CanData(0x18d, (raw << 52).to_bytes(8, 'little'), 0)])])
    assert state.gearShifter == 'drive'
  assert all(0x18d not in parser.addresses for parser in ci.can_parsers.values())
