"""Optional warning extension; unchanged steering and no ADAS admission."""
import pytest
from opendbc.can.packer import CANPacker
from opendbc.car.structs import car
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.safety.tests.libsafety import libsafety_py

PACKER = CANPacker('landrover_defender_2023')


def packet(address,bus,data):
  if isinstance(bus, bytes):
    bus,data=data,bus
  return libsafety_py.make_CANPacket(address,bus,data)


def frame(kind, flags, token=0, counter=1):
  data=bytes([counter,kind,flags,token,0,0,0])
  return packet(0x1f9,1,bytes([defender_crc(data[:4])])+data)


@pytest.fixture
def safety():
  s=libsafety_py.libsafety
  assert s.set_safety_hooks(car.CarParams.SafetyModel.landrover,7)==0
  s.init_tests();s.set_timer(100)
  s.safety_rx_hook(packet(0x1fa,1,bytes.fromhex('2f0200000b000000')))
  data=bytes([0xc1,0,50,0,0,0,0])  # valid OFF/gray HUD core.
  s.safety_rx_hook(packet(0x1fb,1,bytes([defender_crc(data[:4])])+data))
  s.safety_rx_hook(packet(*PACKER.make_can_msg('GearPRND',0,{'PRND':0})))
  s.safety_rx_hook(packet(*PACKER.make_can_msg('Info02',0,{'WheelSpeed':0})))
  return s


@pytest.mark.parametrize('flags', range(128))
def test_runtime_flags_match_type_contract(safety,flags):
  assert bool(safety.safety_tx_hook(frame(0x30,flags))) == ((flags&0x68)==8)


@pytest.mark.parametrize('kind', [0x21,0x22])
@pytest.mark.parametrize('flags', range(128))
def test_c1_flags_are_exact_and_manual_requires_stationary_disengaged(safety,kind,flags):
  assert bool(safety.safety_tx_hook(frame(kind,flags))) == (flags==8)


@pytest.mark.parametrize('kind', [0x40,0x23,0x31,0xff])
@pytest.mark.parametrize('flags', range(128))
def test_adas_and_unknown_types_are_never_permitted(safety,kind,flags):
  assert not safety.safety_tx_hook(frame(kind,flags))


@pytest.mark.parametrize('case', ['crc','stale_hud','moving','gas','brake','lateral','controls'])
def test_runtime_and_manual_context_boundaries(safety,case):
  if case=='crc':
    data=bytes([0,1,0x21,8,0,0,0,0]);assert not safety.safety_tx_hook(packet(0x1f9,1,data));return
  if case=='stale_hud': safety.set_timer(200_100)
  elif case=='moving': safety.safety_rx_hook(packet(*PACKER.make_can_msg('Info02',0,{'WheelSpeed':10})))
  elif case=='gas': safety.safety_rx_hook(packet(*PACKER.make_can_msg('GasPedal_ON',0,{'GasPedalDriver':1})))
  elif case=='brake': safety.safety_rx_hook(packet(*PACKER.make_can_msg('StopAndGo',0,{'BrakeDriver':1})))
  elif case=='lateral': safety.set_controls_allowed_lateral(True)
  elif case=='controls': safety.set_controls_allowed(True)
  assert not safety.safety_tx_hook(frame(0x21,8))
  assert safety.safety_tx_hook(frame(0x20,0))  # cancellation is still possible.


def test_normal_zero_and_historical_output_permissions_remain(safety):
  for kind in (0,0x10,*range(0x11,0x1d)):
    assert safety.safety_tx_hook(frame(kind,0))


def test_reset_loses_fresh_hud_but_does_not_block_plain_hud(safety):
  safety.set_safety_hooks(car.CarParams.SafetyModel.landrover,7)
  assert not safety.safety_tx_hook(frame(0x30,9))
  assert safety.safety_tx_hook(frame(0,0))
