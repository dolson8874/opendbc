"""PC-only arbitrary payload coordinates; independent raw-bit preservation."""
import pytest

from opendbc.car.landrover.warning_coordinate_trial import CoordinateTrial, layout, preset
from opendbc.car.landrover.tests.test_oem_warning import frame
from opendbc.car.landrover.tests.test_warning_bench import seal, bitcrc


def original_frame(selector):
  data=bytearray(frame(cycle=selector,requested=False))
  if selector==2:data[10]=bitcrc(data[11:18],8,0x1d,0)^0x25
  return seal(data)
from opendbc.car.landrover.warning_bench import WarningBenchTrial


@pytest.mark.parametrize('selector', [1, 2])
@pytest.mark.parametrize('bit', range(248))
def test_every_envelope_bit_protects_metadata_checksums_and_counter(selector,bit):
  protected = bit < 16 or bit >= 224 or selector == 2 and 80 <= bit <= 91
  if protected:
    with pytest.raises(ValueError):CoordinateTrial(selector,bit,1,'intel',1)
    return
  trial=CoordinateTrial(selector,bit,1,'intel',1)
  original=original_frame(selector)
  derived=trial.preview(original)
  assert derived[bit//8] & (1 << (bit%8))
  checksum=set(range(224,248)) | (set(range(80,88)) if selector==2 else set())
  for b in range(248):
    if b!=bit and b not in checksum:assert (derived[b//8] ^ original[b//8]) & (1 << (b%8)) == 0
  assert derived[:2]==original[:2]
  assert trial.plan()['firmwareOpcode'] is None and not trial.plan()['runtimeAvailable']
  fixture,_=layout();helper=WarningBenchTrial()
  assert helper._frame_crc(derived)==fixture.sigs['FRAME_CRC24_RAW'].get_raw_value(derived)
  if selector==2:assert helper._inner_crc(derived)==fixture.sigs['C2_PDU_CRC_RAW'].get_raw_value(derived)


@pytest.mark.parametrize('order,start', [('intel',17),('motorola',22)])
@pytest.mark.parametrize('size', [1,7,13,32,64])
def test_multibit_endianness_and_raw_value(order,start,size):
  trial=CoordinateTrial(1,start,size,order,(1<<size)-1)
  out=trial.preview(frame(requested=False))
  assert all(out[b//8]&(1<<(b%8))for b in trial.positions)
  zero=CoordinateTrial(1,start,size,order,0).preview(frame(requested=False))
  assert all(not zero[b//8]&(1<<(b%8))for b in trial.positions)


@pytest.mark.parametrize('args', [(0,69,1,'motorola',1),(3,69,1,'motorola',1),(1,69,0,'motorola',1),
 (1,69,1,'motorola',2),(1,69,1,'motorola',True),(1,-1,1,'intel',0),(2,79,2,'intel',0),
 (2,92,2,'motorola',0),(1,220,8,'intel',0),(1,69,209,'intel',0)])
def test_invalid_and_overlapping_protected_ranges_are_rejected(args):
  with pytest.raises(ValueError):CoordinateTrial(*args)


def test_named_presets_match_legacy_positions_without_changing_main_request_signal():
  both=preset('WarnDriverHandleBoth');hands=preset('WarnningDriverHandle')
  assert (both.start_bit,hands.start_bit,both.size,hands.size)==(69,70,1,1)
  original=frame(requested=False)
  for trial,mask in ((both,0x20),(hands,0x40)):
    out=trial.preview(original)
    assert out[8]^original[8]==mask
    assert original[8]==0


@pytest.mark.parametrize('problem',['class','crc','native_warning','null'])
def test_bad_original_or_existing_warning_is_not_laundered(problem):
  b=frame(cycle=2 if problem=='class'else 1, requested=problem=='native_warning',flags=0 if problem=='null'else 4)
  if problem=='crc':b=b[:-1]+bytes([b[-1]^1])
  with pytest.raises(ValueError):preset('WarnDriverHandleBoth').preview(b)


@pytest.mark.parametrize('order,start', [('intel',17),('motorola',22)])
@pytest.mark.parametrize('size', [7,13,32,64,128])
def test_nonuniform_values_recover_in_declared_byte_order(order,start,size):
  value=int('a52db1c79e'*5,16)&((1<<size)-1)
  out=CoordinateTrial(1,start,size,order,value).preview(frame(requested=False))
  if order=='intel':actual=(int.from_bytes(out,'little')>>start)&((1<<size)-1)
  else:
    stream=''.join(f'{b:08b}'for b in out)
    index=(start//8)*8+7-start%8
    actual=int(stream[index:index+size],2)
  assert actual==value


def test_full_class1_payload_and_class2_counter_remain_well_defined():
  trial=CoordinateTrial(1,16,208,'intel',(1<<208)-1)
  assert trial.preview(frame(requested=False))[2:28]==b'\xff'*26
  original=bytearray(original_frame(2));original[11]=15
  original[10]=bitcrc(original[11:18],8,0x1d,0)^0x25;original=seal(original)
  out=CoordinateTrial(2,100,8,'intel',0x5a).preview(original)
  assert out[11]&15==15 and out[:2]==original[:2]


def test_bad_inner_crc_with_valid_outer_crc_is_rejected():
  original=bytearray(original_frame(2));original[10]^=1
  with pytest.raises(ValueError,match='pdu_crc'):CoordinateTrial(2,100,1,'intel',1).preview(seal(original))
