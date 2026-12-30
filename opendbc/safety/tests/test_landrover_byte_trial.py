"""Native trial admission with actual RX observations, not ECU effect tests."""
import pytest
from opendbc.can.packer import CANPacker
from opendbc.car.structs import CarParams
from opendbc.car.landrover.warning_byte_trial import ByteTrial
from opendbc.car.landrover.warning_byte_wire import ByteWireCodec
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_landrover_warning_runtime import packet, frame

P=CANPacker('landrover_defender_2023')
CODEC=ByteWireCodec(P,'WARNING_BYTE_COMMAND')
TRIAL=ByteTrial(1,'PAYLOAD_BYTE_00',255,7,'MASKED_SET')


def context(s,us,*,build=14,gear=0,wheel=0,gas=0,brake=0,hud=True):
  s.set_timer(us)
  for name,values in (('GearPRND',{'PRND':gear}),('WheelSpeedFront',{'SpeedLeft':wheel,'SpeedRight':0}),
      ('WheelSpeedRear',{'SpeedLeft':0,'SpeedRight':wheel}),('GasPedal_ON',{'GasPedalDriver':gas}),('StopAndGo',{'BrakeDriver':brake})):
    s.safety_rx_hook(packet(*P.make_can_msg(name,0,values)))
  s.safety_rx_hook(packet(0x1fa,1,bytes([0x2f,2,0,0,build,0,0,0])))
  if hud:
    v=dict(CRUISE_OFF=1,GRAY=1,MODE_RAW=6,H_RAW=50,ROLLING_COUNTER=(us//40000)%16)
    _,d,_=P.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP',1,v)
    v['CRC']=defender_crc(d[1:5]);s.safety_rx_hook(packet(*P.make_can_msg('CRUISE_HUD_FLEXRAY_TO_OP',1,v)))


def tx(s,c,trial=None,token=0):
  return s.safety_tx_hook(packet(*CODEC.encode(counter=c,trial=trial,token=token)))


@pytest.fixture
def s():
  s=libsafety_py.libsafety
  assert s.set_safety_hooks(CarParams.SafetyModel.landrover,7)==0
  s.init_tests();context(s,100)
  return s


def arm(s,counter=1):
  for i in range(7):
    context(s,100+i*40000)
    assert tx(s,(counter+i)%256)
  return (counter+7)%256


def test_neutral_then_new_token_and_exact_two_second_absolute_limit(s):
  c=arm(s)
  context(s,280100);assert tx(s,c,TRIAL,1)
  for i in range(1,50):
    context(s,280100+i*40000)
    assert tx(s,(c+i)%256,TRIAL,1)
  context(s,2280100)
  assert not tx(s,(c+50)%256,TRIAL,1)
  # A neutral sequence cannot revive the already consumed token.
  for i in range(7):
    context(s,2320100+i*40000);assert tx(s,(c+51+i)%256)
  context(s,2600100)
  assert not tx(s,(c+58)%256,TRIAL,1)


@pytest.mark.parametrize('change',['gear','wheel','gas','brake','controls','lateral','hud','identity','lease','warning'])
def test_invalid_context_and_priority_retire_active(s,change):
  c=arm(s);context(s,280100);assert tx(s,c,TRIAL,1)
  if change in ('gear','wheel','gas','brake'):context(s,320100,**{change:1})
  elif change=='controls':s.set_controls_allowed(True)
  elif change=='lateral':s.set_controls_allowed_lateral(True)
  elif change=='identity':context(s,320100,build=13)
  elif change=='hud':context(s,480100,hud=False)
  elif change=='lease':context(s,480100)
  elif change=='warning':assert s.safety_tx_hook(frame(0x30,9,token=2))
  assert not tx(s,c+1,TRIAL,1)


@pytest.mark.parametrize('build',[6,11,12,13,16])
def test_other_images_cannot_even_prime_byte_channel(s,build):
  context(s,100,build=build);assert not tx(s,1)


@pytest.mark.parametrize('delta',[0,128,129,255])
def test_bad_counter_does_not_renew_lease(s,delta):
  c=arm(s);context(s,280100);assert tx(s,c,TRIAL,1)
  assert not tx(s,(c+delta)%256,TRIAL,1)
  context(s,480100);assert not tx(s,(c+1)%256,TRIAL,1)


def test_counter_and_token_wrap_with_new_neutral(s):
  c=arm(s,250);context(s,280100);assert tx(s,c,TRIAL,255)
  for i in range(7):
    context(s,320100+i*40000);assert tx(s,(c+1+i)%256)
  context(s,600100);assert tx(s,(c+8)%256,TRIAL,1)


def test_different_settings_same_token_withdraws_and_cannot_resume(s):
  c=arm(s);context(s,280100);assert tx(s,c,TRIAL,1)
  assert not tx(s,c+1,ByteTrial(1,'PAYLOAD_BYTE_00',255,8,'MASKED_SET'),1)
  assert not tx(s,c+2,TRIAL,1)


@pytest.mark.parametrize('offset,value',[(2,0x51),(3,0),(4,0x40),(4,52),(5,0),(7,3)])
def test_correct_crc_bad_fields_rejected(s,offset,value):
  c=arm(s);context(s,280100)
  _,d,_=CODEC.encode(counter=c,trial=TRIAL,token=1)
  raw=bytearray(d);raw[offset]=value;raw[0]=defender_crc(raw[1:])
  assert not s.safety_tx_hook(packet(0x1fc,1,raw))


@pytest.mark.parametrize('selector,index,mask,value',[(2,8,255,255),(2,9,15,15),(1,6,0x60,0),(2,10,1,0)])
def test_raw_requests_cannot_bypass_protected_crc_counter_or_warning(s,selector,index,mask,value):
  c=arm(s);context(s,280100)
  raw=bytearray([0,c,0x50,1,(index<<1)|(selector-1),mask,value,2]);raw[0]=defender_crc(raw[1:])
  assert not s.safety_tx_hook(packet(0x1fc,1,raw))


@pytest.mark.parametrize('change',['gear','wheel','gas','brake','identity','malformed'])
def test_even_a_transient_rx_loss_consumes_old_trial_before_recovery(s,change):
  c=arm(s);context(s,280100);assert tx(s,c,TRIAL,1)
  if change in ('gear','wheel','gas','brake'):context(s,300100,**{change:1})
  elif change=='identity':context(s,300100,build=13)
  else:
    address,data,bus=P.make_can_msg('WheelSpeedFront',0,{})
    s.safety_rx_hook(packet(address,bus,data[:7]))
  context(s,320100)
  assert not tx(s,c+1,TRIAL,1)


@pytest.mark.parametrize('case',['bus','extended','dlc','crc'])
def test_wire_envelope_cannot_prime_channel(s,case):
  _,data,_=CODEC.encode(counter=1)
  msg=packet(0x1fc,0 if case=='bus'else 1,data[:7] if case=='dlc'else data)
  if case=='extended':msg.extended=1
  if case=='crc':msg.data[0]^=1
  assert not s.safety_tx_hook(msg)


def test_malformed_optional_rx_never_refreshes_valid_input_deadlines(s):
  c=arm(s);context(s,280100);assert tx(s,c,TRIAL,1)
  address,data,bus=P.make_can_msg('WheelSpeedFront',0,{})
  s.set_timer(450100)
  s.safety_rx_hook(packet(address,bus,data[:7]))
  # Optional observations are outside the mandatory RX set: global return
  # is not a validity report for this channel. The brand observer rejects it.
  s.set_timer(480100)
  assert not tx(s,c+1,TRIAL,1)
