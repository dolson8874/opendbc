"""Fake-clock sweep schedule: no sender, CAN device, MCU or FPGA access."""
import pytest

from opendbc.car.landrover.warning_byte_sweep import ByteSweepPlan, ByteSweepRun, HOLD_NS, NEUTRAL_NS, PROGRESS_NS
from opendbc.car.landrover.warning_byte_wire import ByteWireFixture


class Tokens:
  def __init__(self):self.value=0;self.used=[]
  def __call__(self):
    self.value=self.value%255+1;self.used.append(self.value);return self.value


@pytest.mark.parametrize('selector,index,count', [(1,0,256),(1,5,64),(1,6,64),(1,13,64),(1,18,16),
 (2,0,256),(2,9,4),(2,10,128),(2,11,256)])
def test_all_raw_byte_cases_are_enumerated_without_hiding_excluded_values(selector,index,count):
  plan=ByteSweepPlan(selector,index)
  cases,excluded=plan.enumerate()
  assert len(cases)==count and len(cases)+len(excluded)==256
  assert sorted([c.value for c in cases]+[v for v,_ in excluded])==list(range(256))
  assert len({(c.mask,c.value)for c in cases})==count
  assert all(c.selector==selector and c.plan()['payloadIndex']==index and c.operation=='MASKED_SET' for c in cases)
  assert plan.enumerate() is plan.enumerate()  # No repeated UI per-frame expansion.


@pytest.mark.parametrize('args', [(2,8),(1,26),(0,0),(True,0),(1,True),(1,0,-1),(1,0,0,256),
 (1,0,5,4),(1,0,0,5,0),(1,0,0,5,True),(1,6,0,1)])
def test_invalid_or_fully_protected_plan_is_rejected(args):
  with pytest.raises(ValueError):ByteSweepPlan(*args)


@pytest.mark.parametrize('index', [0,6,9,10])
def test_full_permitted_sweep_holds_each_value_exactly_two_seconds_and_completes_once(index):
  plan=ByteSweepPlan(2 if index==9 else 1,index)
  run=ByteSweepRun();tokens=Tokens();codec=ByteWireFixture(enable_fixture=True)
  assert run.start(plan,0,eligible=True,source_epoch=0)
  begin={};end={};last=None;last_deadline={};neutral_count=0
  total=NEUTRAL_NS+len(plan.cases)*(HOLD_NS+NEUTRAL_NS)
  for t in range(0,total+10_000_000,10_000_000):
    output=run.tick(t,eligible=True,source_epoch=0,allocate_token=tokens)
    if output.trial is not None:
      key=(output.case_index,output.token)
      begin.setdefault(key,t)
      last_deadline.setdefault(key,output.deadline_ns)
      assert output.deadline_ns==last_deadline[key]  # Repeated ticks never extend the hold.
      assert output.trial==plan.cases[output.case_index]
      assert output.deadline_ns-output.phase_started_ns==2_000_000_000
      # Format check only. The scheduler is not transport-counter acceptance.
      addr,data,bus=codec.encode(counter=(t//10_000_000)%256,trial=output.trial,token=output.token)
      assert codec.decode(addr,bus,data).trial==output.trial
    else:
      neutral_count+=1
    if last is not None and output.trial is None:end.setdefault(last,t)
    last=(output.case_index,output.token)if output.trial is not None else None
  assert run.state=='COMPLETE' and not run.running
  assert len(begin)==len(end)==len(plan.cases)==len(tokens.used)
  assert all(end[k]-start==HOLD_NS for k,start in begin.items())
  assert [plan.cases[i].value for i,_ in begin]==[c.value for c in plan.cases]
  assert neutral_count==100*(len(plan.cases)+1)+1
  n=len(tokens.used)
  for i in range(5):assert run.tick(total+i,eligible=True,source_epoch=0,allocate_token=tokens).trial is None
  assert len(tokens.used)==n  # Completion never automatically restarts or advances another byte.


def test_counter_byte_is_four_distinct_effective_high_nibble_requests():
  plan=ByteSweepPlan(2,9)
  assert [c.value for c in plan.cases]==[0xc0,0xd0,0xe0,0xf0]
  assert all(c.mask==0xf0 for c in plan.cases)


@pytest.mark.parametrize('event', ['cancel','context','epoch','clock','gap','restart'])
def test_every_stop_discards_execution_and_cannot_resume_on_recovery(event):
  run=ByteSweepRun();tokens=Tokens();plan=ByteSweepPlan(1,0,0,2)
  assert run.start(plan,0,eligible=True,source_epoch=0)
  for t in range(0,NEUTRAL_NS+1,10_000_000):out=run.tick(t,eligible=True,source_epoch=0,allocate_token=tokens)
  assert out.trial is not None
  now=NEUTRAL_NS+10_000_000
  if event=='cancel':run.stop()
  if event=='restart':run=ByteSweepRun()
  kw=dict(eligible=event!='context',source_epoch=1 if event=='epoch'else 0,allocate_token=tokens)
  if event=='clock':now=NEUTRAL_NS-1
  if event=='gap':now=NEUTRAL_NS+PROGRESS_NS
  assert run.tick(now,**kw).trial is None
  n=len(tokens.used)
  for i in range(1,21):
    assert run.tick(now+i*10_000_000,eligible=True,source_epoch=0,allocate_token=tokens).trial is None
  assert len(tokens.used)==n


def test_busy_reconfiguration_is_not_queued_and_no_source_file_restores_state():
  run=ByteSweepRun();first=ByteSweepPlan(1,0,1,1);second=ByteSweepPlan(1,1,3,3)
  assert not run.start(first,0,eligible=1,source_epoch=0)
  assert run.start(first,0,eligible=True,source_epoch=0)
  assert not run.start(second,1,eligible=True,source_epoch=0)
  assert run.plan==first
  assert ByteSweepRun().plan is None
  with pytest.raises(ValueError):run.start(first,0,eligible=True,source_epoch=True)


@pytest.mark.parametrize('token', [0,True,256,-1])
def test_invalid_token_allocation_cancels_the_run(token):
  run=ByteSweepRun();assert run.start(ByteSweepPlan(1,0,0,0),0,eligible=True,source_epoch=0)
  for t in range(0,NEUTRAL_NS,10_000_000):run.tick(t,eligible=True,source_epoch=0,allocate_token=lambda:token)
  with pytest.raises(ValueError):run.tick(NEUTRAL_NS,eligible=True,source_epoch=0,allocate_token=lambda:token)
  assert not run.running


def test_consumed_token_history_survives_cancel_and_requires_fresh_token():
  run=ByteSweepRun();plan=ByteSweepPlan(1,0,0,0)
  def start(t):
    assert run.start(plan,t,eligible=True,source_epoch=0)
    for n in range(t,t+NEUTRAL_NS,10_000_000):run.tick(n,eligible=True,source_epoch=0,allocate_token=lambda:9)
    return run.tick(t+NEUTRAL_NS,eligible=True,source_epoch=0,allocate_token=lambda:9)
  assert start(0).token==9;run.stop()
  with pytest.raises(ValueError,match='stale'):start(2_000_000_000)
  assert run.reason=='TOKEN_ERROR'
