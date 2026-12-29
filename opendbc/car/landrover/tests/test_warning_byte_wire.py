"""Independent FPGA-v1 examples and malformed records; no transport is opened."""
from pathlib import Path

import pytest

from opendbc.can.dbc import DBC
from opendbc.car.landrover.warning_byte_trial import ByteTrial, byte_preset
from opendbc.car.landrover.warning_byte_wire import ByteWireFixture
from opendbc.car.landrover.tests.test_warning_bench import bitcrc

VECTORS = (
  '91 01 00 00 00 00 00 00',
  'd2 02 50 01 0c 20 20 01',
  'fe 03 50 02 0c 40 40 01',
  '2f 04 50 03 15 02 02 01',
  'bf 05 50 04 17 30 20 02',
)


def sealed(data):
  raw = bytearray(data)
  raw[0] = bitcrc(raw[1:], 8, 0x1d, 0) ^ 0xcc
  return bytes(raw)


def commands():
  return (None, byte_preset('WarnDriverHandleBoth'), byte_preset('WarnningDriverHandle'),
          ByteTrial(2,'PAYLOAD_BYTE_10',2,2,'OR'), ByteTrial(2,'PAYLOAD_BYTE_11',0x30,0x20,'MASKED_SET'))


@pytest.mark.parametrize('i', range(5))
def test_exact_independent_fpga_vectors(i):
  codec = ByteWireFixture(enable_fixture=True)
  trial = commands()[i]
  address, data, bus = codec.encode(counter=i+1, trial=trial, token=i)
  assert (address, bus, data.hex()) == (0x1fc, 1, bytes.fromhex(VECTORS[i]).hex())
  assert data == sealed(data)
  decoded = codec.decode(address, bus, data)
  assert (decoded.counter,decoded.token,decoded.trial) == (i+1,i,trial)
  # The runtime DBC shares the exact wire; registration does not grant TX.
  assert DBC('landrover_defender_2023').addr_to_msg[address].name == 'WARNING_BYTE_COMMAND'


@pytest.mark.parametrize('i', range(5))
@pytest.mark.parametrize('bit', range(64))
def test_single_bit_corruption_is_detected(i, bit):
  data = bytearray.fromhex(VECTORS[i]);data[bit//8] ^= 1 << (bit%8)
  with pytest.raises(ValueError, match='crc'):
    ByteWireFixture().decode(0x1fc,1,bytes(data))


@pytest.mark.parametrize('selector', [1,2])
@pytest.mark.parametrize('index', range(26))
def test_packed_class_index_roundtrip_and_reserved_zero(selector,index):
  if selector==2 and index==8:
    return
  mask = 0xf0 if selector==2 and index==9 else 255
  trial = ByteTrial(selector,f'PAYLOAD_BYTE_{index:02}',mask,mask,'OR')
  codec=ByteWireFixture(enable_fixture=True)
  addr,data,bus=codec.encode(counter=255,trial=trial,token=255)
  assert data[4] == (index<<1)|(selector-1)
  assert codec.decode(addr,bus,data).trial==trial


@pytest.mark.parametrize('offset,value', [(2,0x21),(2,0x22),(2,0x30),(2,0x40),(2,0x51),(3,0),(4,0x40),(4,0x80),
 (4,52),(4,63),(5,0),(5,1),(6,0x21),(7,0),(7,3),(7,0x81)])
def test_crc_valid_bad_kind_token_reserved_mask_or_value_is_rejected(offset,value):
  data=bytearray.fromhex(VECTORS[1]);data[offset]=value
  with pytest.raises(ValueError):
    ByteWireFixture().decode(0x1fc,1,sealed(data))


@pytest.mark.parametrize('selector,index,forbidden', [(2,8,0xff),(2,9,0x0f)])
def test_every_protected_mask_intersection_is_rejected_even_if_value_matches(selector,index,forbidden):
  codec=ByteWireFixture()
  for mask in range(1,256):
    if mask&forbidden:
      data=sealed(bytes([0,1,0x50,1,(index<<1)|(selector-1),mask,mask,1]))
      with pytest.raises(ValueError):
        codec.decode(0x1fc,1,data)


@pytest.mark.parametrize('selector,index,protected', [(1,5,0xc0),(1,6,0x60),(1,13,3),(1,18,0x17),(2,9,0xc0),(2,10,1)])
def test_warning_bits_cannot_be_forced_zero_even_before_original_warning_observation(selector,index,protected):
  for bit in range(8):
    if protected&(1<<bit):
      for operation in ('MASKED_SET',):
        with pytest.raises(ValueError,match='warning_clear'):
          ByteTrial(selector,f'PAYLOAD_BYTE_{index:02}',1<<bit,0,operation)
      assert ByteTrial(selector,f'PAYLOAD_BYTE_{index:02}',1<<bit,0,'OR').apply(255)==255


@pytest.mark.parametrize('offset', range(2,8))
def test_noncanonical_cancel_is_rejected(offset):
  raw=bytearray.fromhex(VECTORS[0]);raw[offset]=1
  with pytest.raises(ValueError,match='canonical' if offset!=2 else 'active'):
    ByteWireFixture().decode(0x1fc,1,sealed(raw))


@pytest.mark.parametrize('address,bus,data', [(0x1f9,1,bytes.fromhex(VECTORS[0])),(0x1fc,0,bytes.fromhex(VECTORS[0])),
 (0x1fc,2,bytes.fromhex(VECTORS[0])),(0x1fc,True,bytes.fromhex(VECTORS[0])),(0x1fc,1,b''),
 (0x1fc,1,bytes.fromhex(VECTORS[0])[:7]),(0x1fc,1,bytes.fromhex(VECTORS[0])+b'\x00')])
def test_wrong_bus_id_or_dlc_is_rejected(address,bus,data):
  with pytest.raises(ValueError):
    ByteWireFixture().decode(address,bus,data)


def test_default_no_encoding_no_firmware_registration_and_no_freshness_claim():
  codec=ByteWireFixture()
  with pytest.raises(ValueError,match='disabled'):
    codec.encode(counter=1)
  data=bytes.fromhex(VECTORS[1])
  assert codec.decode(0x1fc,1,data)==codec.decode(0x1fc,1,data)  # Form decoding does NOT accept a heartbeat.
  codec=ByteWireFixture(enable_fixture=True)
  for kw in (dict(counter=True),dict(counter=256),dict(counter=0,token=1),dict(counter=0,trial=commands()[1],token=0)):
    with pytest.raises(ValueError):codec.encode(**kw)
  root=Path(__file__).parents[1]
  assert not any('warning_byte_wire' in (root/name).read_text() for name in ('carstate.py','interface.py'))


@pytest.mark.parametrize('param',[0,1,7,15])
def test_current_native_panda_still_rejects_all_candidate_packets(param):
  from opendbc.car.structs import CarParams
  from opendbc.safety.tests.libsafety import libsafety_py
  safety=libsafety_py.libsafety
  assert safety.set_safety_hooks(CarParams.SafetyModel.landrover,param)==0
  safety.init_tests();safety.set_controls_allowed(True)
  for raw in VECTORS:
    assert not safety.safety_tx_hook(libsafety_py.make_CANPacket(0x1fc,1,bytes.fromhex(raw)))
