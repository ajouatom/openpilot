import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from blink_policy import Policy
from blink_can import frames, inactive, crc
from blink_protocol import wire_record
from test_blinker import setup, packet


def update(p, t=10., mode=1, commands=(), **kw):
  values = dict(now=t, mode=mode, ok=True, commands=commands, speed=0., angle=0., gear='drive', remote=True)
  values.update(kw)
  return p.update(**values)


def event(t=10., direction='left', ident='a'):
  return dict(id=ident, time=t, direction=direction)


@pytest.mark.parametrize('mode,speed,held', [(0,0,False),(1,0,True),(1,5/3.6,True),(2,0,True),(1,6/3.6,False)])
def test_manual_threshold_and_mode(mode,speed,held):
  taps, hold = update(Policy(), mode=mode, speed=speed, commands=[event()])
  assert bool(hold) == held
  assert bool(taps) != held


def test_manual_hold_survives_departure_then_completes_turn():
  p = Policy()
  update(p, commands=[event()])
  assert update(p,t=11,speed=3)[1]
  assert update(p,t=12,speed=3,angle=40)[1]
  assert update(p,t=13,speed=3,angle=5)[1]
  assert update(p,t=13.41,speed=3,angle=5)[1] is None


def test_wrong_direction_steering_does_not_complete_selected_turn():
  p = Policy()
  update(p,commands=[event()])
  update(p,t=11,speed=3,angle=-60)
  update(p,t=12,speed=3,angle=0)
  assert update(p,t=13,speed=3)[1]


def test_same_button_cancels_opposite_switches_and_duplicates_do_nothing():
  p = Policy()
  _, first = update(p,commands=[event()])
  assert update(p,t=10.1,commands=[event()])[1]['id'] == first['id']
  assert update(p,t=10.2,commands=[event(10.2,'right','b')])[1]['direction'] == 'right'
  assert update(p,t=10.3,commands=[event(10.3,'right','c')])[1] is None


@pytest.mark.parametrize('kw', [dict(ok=False),dict(mode=0),dict(remote=False),dict(gear='reverse'),dict(angle=float('nan')),dict(t=311)])
def test_manual_hold_cancel_paths(kw):
  p=Policy()
  update(p,commands=[event()])
  assert update(p,**kw)[1] is None


@pytest.mark.parametrize('kind,mode,allowed',[('turn',1,True),('turn',2,True),('lane',1,False),('lane',2,True)])
def test_automatic_modes_and_end(kind,mode,allowed):
  p=Policy()
  update(p,mode=mode)
  assert bool(update(p,t=11,mode=mode,automatic=(kind,'left'))[1]) == allowed
  if allowed:
    assert update(p,t=12,mode=mode,automatic=(kind,'left'))[1]
  assert update(p,t=13,mode=mode)[1] is None


def test_no_join_at_startup_setting_change_or_after_stale_model():
  p=Policy()
  assert update(p,automatic=('turn','left'))[1] is None
  assert update(p,t=11,mode=2,automatic=('turn','left'))[1] is None
  update(p,t=12,mode=2)
  assert update(p,t=13,mode=2,automatic=('turn','left'))[1]
  assert update(p,t=14,mode=2,auto_valid=False)[1] is None
  assert update(p,t=15,mode=2,automatic=('turn','left'))[1] is None
  update(p,t=16,mode=2)
  assert update(p,t=17,mode=2,automatic=('turn','left'))[1]


def test_manual_cancel_suppresses_current_automatic_episode():
  p=Policy()
  update(p)
  update(p,t=11,automatic=('turn','left'))
  assert update(p,t=12,commands=[event(12)],automatic=('turn','left'))[1] is None
  assert update(p,t=13,automatic=('turn','left'))[1] is None
  update(p,t=14)
  assert update(p,t=15,automatic=('turn','left'))[1]



def test_reverse_waits_for_actual_idle_and_keeps_only_latest(tmp_path):
  clock,bus,c=setup(tmp_path)
  c.accept(packet())
  for offset,_ in c.pending['schedule'][:]:
    clock[0]=11+offset;c.tick()
  bus.idle=False
  clock[0]=11.8;bus.latest[0x3c1]=(clock[0],bus.original)
  c.accept(packet('right','second',clock[0]));c.tick()
  assert c.pending is None and c.queued['id']=='second'
  clock[0]=12.;bus.latest[0x3c1]=(clock[0],bus.original)
  c.accept(packet('left','third',clock[0]));c.tick()
  assert c.queued['id']=='third'
  clock[0]=13.;bus.latest[0x3c1]=(clock[0],bus.original)
  bus.idle=True
  c.accept(dict(token='session',ok=True,guard_deadline=13.3,events=[]));c.tick()
  assert c.pending['id']=='third' and c.queued is None


@pytest.mark.parametrize('fault',['driver','guard','disconnect','timeout'])
def test_waiting_intention_revoked_without_later_replay(tmp_path,fault):
  clock,bus,c=setup(tmp_path)
  c.owned=dict(original=bus.original,until=20)
  bus.idle=False
  p=packet('right');p['events'][0]['device']='remote';p['devices']=['remote']
  c.accept(p)
  assert c.queued
  clock[0]=11.1
  bus.latest[0x3c1]=(clock[0],bytes(8) if fault=='driver' else bus.original)
  if fault=='guard':c.guard_deadline=0
  elif fault=='disconnect':c.accept(dict(token='session',ok=True,guard_deadline=11.4,events=[],devices=[]))
  elif fault=='timeout':clock[0]=14.3;c.guard_deadline=14.6;bus.latest[0x3c1]=(clock[0],bus.original)
  c.tick()
  assert c.queued is None and not bus.sent


def test_only_one_touch_can_is_sent_for_a_continuing_hold(tmp_path):
  clock,bus,c=setup(tmp_path)
  h=dict(id='hold',direction='left',source='turn',deadline=11.39)
  for dt in (0.,.037063,.086550,.217974,.257611,.297840,.6,1.,2.,3.,5.):
    clock[0]=11+dt;bus.latest[0x3c1]=(clock[0],bus.original)
    c.accept(dict(token='session',ok=True,guard_deadline=clock[0]+.3,events=[],hold=h));c.tick()
  assert len(bus.sent)==6 and c.status['accepted_id']=='hold'
  assert bus.modes==[True,False]


def test_native_hold_reader_clears_stale_and_preserves_unrelated_vehicles(tmp_path):
  import json
  from types import SimpleNamespace
  from openpilot.selfdrive.carrot.bluetooth.physical import HoldReader
  path=tmp_path/'lease.json'
  params=SimpleNamespace(get_int=lambda _:1)
  cp=SimpleNamespace(carFingerprint='PROTOCOL_MATCHED_CAR',
      brand='hyundai', passive=False, openpilotLongitudinalControl=True, extFlags=1 << 19)
  reader=HoldReader(cp,params,path)
  path.write_text(json.dumps(dict(stamp=10.,mode=1,fingerprint=cp.carFingerprint,direction='left',override=True)))
  assert reader.read(True,10.1)==2
  assert reader.read(True,10.36)==1
  assert reader.read(False,10.2)==1
  cp.extFlags=0
  assert HoldReader(cp,params,path).read(True,10.1)==0
  params.get_int=lambda _:0
  assert reader.read(True,10.7)==0


@pytest.mark.parametrize('value',[{}, {'stamp':float('nan')}, {'stamp':12}, {'stamp':10,'fingerprint':'other','mode':1,'direction':'left'}])
def test_invalid_native_hold_lease_never_sets_hold(value):
  from openpilot.selfdrive.carrot.bluetooth.physical import lease_value
  assert lease_value(value,10.1,'PROTOCOL_MATCHED_CAR')==0


def test_unaccepted_start_expires_without_becoming_invisible_toggle():
  p=Policy()
  update(p,commands=[event()])
  assert p.acknowledged(13.9,None)
  assert p.acknowledged(14.01,None) is None
  assert update(p,t=15,commands=[event(15,'left','next')])[1]
  held=p.hold
  assert p.acknowledged(20,held['id'])
  assert p.acknowledged(20,held['id'],driver_override=True) is None


@pytest.mark.parametrize('direction,desire', [('left','turnLeft'),('right','turnRight')])
def test_audio_cue_holds_through_stop_and_desire_end_until_physical_turn(direction,desire):
  from blink_policy import AutomaticSignals
  a,p=AutomaticSignals(),Policy()
  def step(t,cue=0.,atc_type='none',turn='none',speed=0.,angle=0.,heading=0.):
    auto=a.update(t,1,True,cue,direction,atc_type,turn,speed=speed,angle=angle,heading=heading)
    return update(p,t=t,automatic=auto)[1]
  assert step(10) is None
  first=step(11,11,'turn '+direction)
  assert first and first['direction']==direction
  assert step(12,11,'turn '+direction)['id']==first['id']
  assert step(13,11,'turn '+direction,desire)['id']==first['id']
  # Losing turn desire at a red light is not a completed physical turn.
  assert step(14,11,'turn '+direction)['id']==first['id']
  assert step(74,11,'turn '+direction)['id']==first['id']
  sign=1 if direction=='left' else -1
  assert step(75,11,'turn '+direction,speed=3.,angle=90*sign,heading=-.5*sign)['id']==first['id']
  # Navigation can advance before the steering wheel has returned.
  assert step(76,11,'straight',speed=3.,angle=50*sign,heading=-1.*sign)['id']==first['id']
  assert step(77,11,'straight',speed=3.,angle=5*sign,heading=-1.5*sign)['id']==first['id']
  assert step(77.41,11,'straight',speed=3.,angle=5*sign,heading=-1.5*sign) is None
  assert step(78,11,'turn '+direction) is None


@pytest.mark.parametrize('fault', ['startup','stale','future','invalid','disabled','setting','navigation','opposite'])
def test_audio_cue_never_replays_or_starts_wrong_turn(fault):
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  if fault!='startup':a.update(10,1,True,0.,'none','none','none')
  mode=0 if fault=='disabled' else 2 if fault=='setting' else 1
  cue=9. if fault=='stale' else 12. if fault=='future' else 11.
  atc_type='none' if fault=='navigation' else 'turn left'
  desire='turnRight' if fault=='opposite' else 'none'
  assert a.update(11,mode,fault!='invalid',cue,'left',atc_type,desire) is None
  assert a.update(11.1,1,True,cue,'left','turn left','none') is None


def test_audio_cue_cancel_before_entry_and_stale_recovery():
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  assert a.update(11,1,True,11.,'left','turn left','none')==('turn','left')
  assert a.update(11.1,1,True,11.,'left','none','none') is None
  assert a.update(11.2,1,True,11.,'left','turn left','none') is None
  assert a.update(12,1,True,12.,'left','turn left','none')
  assert a.update(12.1,1,False,0.,'none','','none') is None
  assert a.update(12.2,1,True,12.,'left','turn left','turnLeft') is None


def test_audio_cue_same_button_cancel_does_not_restart_on_turn_entry():
  from blink_policy import AutomaticSignals
  a,p=AutomaticSignals(),Policy()
  a.update(10,1,True,0.,'none','none','none');update(p)
  auto=a.update(11,1,True,11.,'left','turn left','none')
  assert update(p,t=11,automatic=auto)[1]
  assert update(p,t=11.1,automatic=auto,commands=[event(11.1)])[1] is None
  auto=a.update(12,1,True,11.,'left','turn left','turnLeft')
  assert update(p,t=12,automatic=auto)[1] is None


def test_mode_two_lane_start_still_waits_and_does_not_join_on_setting_change():
  from blink_policy import AutomaticSignals
  a,p=AutomaticSignals(),Policy()
  def step(t,mode,lane=None):
    auto=a.update(t,mode,True,0.,'none','fork left','none',lane)
    return update(p,t=t,mode=mode,automatic=auto)[1]
  assert step(10,1) is None
  assert step(11,1,'left') is None
  assert step(12,2,'left') is None
  assert step(13,2,'left') is None
  assert step(14,2) is None
  assert step(15,2,'left')['source']=='lane'
  assert step(16,2) is None


def test_actual_audio_event_produces_timestamp_and_direction_only_on_cue():
  import ast
  from types import SimpleNamespace as NS
  path=Path(__file__).resolve().parents[2]/'openpilot/selfdrive/selfdrived/selfdrived.py'
  tree=ast.parse(path.read_text(encoding='utf8'))
  cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='SelfdriveD')
  fn=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='update_atc_events')
  ns={'time':NS(monotonic_ns=lambda:11000000000),
      'LaneChangeState':NS(off='off',preLaneChange='preLaneChange',laneChangeStarting='laneChangeStarting'),
      'LaneChangeDirection':NS(left='left',right='right'),
      'EventName':NS(audioTurn='turn',audioLaneChange='lane')}
  exec(compile(ast.Module(body=[fn],type_ignores=[]),str(path),'exec'),ns)
  class SM(dict):
    alive={'carrotMan':True,'modelV2':False}
  sm=SM(carrotMan=NS(atcType='none'));events=[]
  obj=NS(sm=sm,events=NS(add=events.append),atc_type_last='',atc_turn_start=0,atc_turn_direction='none')
  run=ns['update_atc_events']
  for value in ('fork left prepare','fork left'):
    sm['carrotMan'].atcType=value;run(obj)
  assert events==[] and obj.atc_turn_start==0
  sm['carrotMan'].atcType='turn left';run(obj)
  assert events==['turn'] and obj.atc_turn_start==11000000000 and obj.atc_turn_direction=='left'
  run(obj)
  assert events==['turn']
  sm['carrotMan'].atcType='none';run(obj)
  sm['carrotMan'].atcType='turn right';run(obj)
  assert events==['turn','turn'] and obj.atc_turn_direction=='right'


def test_audio_cue_schema_roundtrip():
  pytest.importorskip('capnp')
  from openpilot.cereal import log
  msg=log.SelfdriveState.new_message(atcTurnStartMonoTime=11000000000,atcTurnDirection='left')
  with log.SelfdriveState.from_bytes(msg.to_bytes()) as read:
    assert read.atcTurnStartMonoTime==11000000000 and str(read.atcTurnDirection)=='left'


@pytest.mark.parametrize('stopped_speed', [0., -.003020115/3.6])
def test_actual_source_loop_starts_from_audio_cue_before_model_turn(monkeypatch, stopped_speed):
  import blink_source as source
  from opendbc.car.hyundai.values import HyundaiSafetyFlags
  import json
  import types
  from contextlib import nullcontext
  from types import SimpleNamespace as NS
  from test_blinker import Vehicle
  from openpilot.selfdrive.carrot.bluetooth import model
  clock,sent=[10.],[]
  sm=Vehicle()
  sm['modelV2']=NS(meta=NS(desire='none',autoTurnSignal='none',autoTurnSignalLaneChange=False))
  sm['carrotMan']=NS(atcType='none',xDistToTurn=0)
  sm['livePose']=NS(inputsOK=True,sensorsOK=True,posenetOK=True,orientationNED=NS(valid=True,z=0.))
  sm.services=list(sm);sm.valid=dict.fromkeys(sm,True);sm.alive=dict.fromkeys(sm,True)
  def tick(_):
    i=len(sent);clock[0]=10.+i*.1
    sm.recv_time=dict.fromkeys(sm,clock[0])
    sm['selfdriveState'].atcTurnStartMonoTime=10100000000 if i else 0
    sm['selfdriveState'].atcTurnDirection='left' if i else 'none'
    sm['carrotMan'].atcType='turn left' if i else 'none'
    sm['modelV2'].meta.desire='turnLeft' if i==2 else 'none'
    sm['carState'].vEgo=stopped_speed if 3<=i<=5 else 5.
    sm['carState'].standstill=3<=i<=5
    sm['carState'].steeringAngleDeg=60. if i==6 else 0.
    sm['carControl'].latActive=not 3<=i<=5
    sm['livePose'].orientationNED.z=-.5 if i>=6 else 0.
  sm.update=tick
  fake_params=types.ModuleType('openpilot.common.params')
  fake_params.Params=lambda:NS(get=lambda _:b'cp',get_int=lambda _:1,get_bool=lambda _:True)
  fake_cereal=types.ModuleType('openpilot.cereal')
  from tools.jetlink import indicator_test_io as wire
  fake_cereal.messaging=NS(SubMaster=lambda _:sm, PubMaster=wire.capture())
  fake_cereal.car=NS(CarParams=NS(from_bytes=lambda _:nullcontext(NS(carFingerprint='PROTOCOL_MATCHED_CAR',
      brand='hyundai', passive=False, openpilotLongitudinalControl=True, extFlags=1 << 19,
      safetyConfigs=[NS(safetyParam=HyundaiSafetyFlags.CANFD_BLINKER_KICK)]))))
  monkeypatch.setitem(sys.modules,'openpilot.common.params',fake_params)
  monkeypatch.setitem(sys.modules,'openpilot.cereal',fake_cereal)
  sock=NS(setblocking=lambda _:None,recv=lambda _:b'',send=lambda raw:sent.append(json.loads(raw)))
  monkeypatch.setattr(source.socket,'socket',lambda **kw:sock)
  monkeypatch.setattr(source.select,'select',lambda *a:([sock] if len(sent)==13 else [],[],[]))
  monkeypatch.setattr(source.time,'monotonic',lambda:clock[0])
  monkeypatch.setattr(source.time,'sleep',lambda _:None)
  monkeypatch.setattr(model,'read_json',lambda *a:{})
  monkeypatch.setattr(model,'config',dict)
  monkeypatch.setattr(model,'atomic_json',lambda *a:None)
  source.main(0)
  assert sent[0]['hold'] is None
  assert sent[1]['hold']['source']=='turn' and sent[1]['hold']['direction']=='left'
  assert sent[2]['hold']['id']==sent[1]['hold']['id']
  assert all(s['hold']['id']==sent[1]['hold']['id'] for s in sent[2:7])
  # Stopped approach survives, but measured turn + wheel return ends at i=7.
  assert all(s['hold'] is None for s in sent[7:])


@pytest.mark.parametrize('fault', ['disabled','lat_disabled','temporary','permanent','reverse','moving_no_intent'])
def test_held_turn_does_not_bypass_driver_permission_or_steering_faults(fault):
  from blink_source import automatic_control_allowed
  from test_blinker import Vehicle
  sm=Vehicle(speed=0.,engaged=False)
  cs,cc,ss=sm['carState'],sm['carControl'],sm['selfdriveState']
  always=True
  if fault in ('disabled','moving_no_intent'):
    always=False
  if fault=='lat_disabled':
    cs.latEnabled=False
  if fault=='temporary':
    cs.steerFaultTemporary=True
  if fault=='permanent':
    cs.steerFaultPermanent=True
  if fault=='reverse':
    cs.gearShifter='reverse'
  if fault=='moving_no_intent':
    cs.vEgo=5.
  assert not automatic_control_allowed(cs,cc,ss,always,True)


def test_audio_cue_needs_lateral_permission_even_during_temporary_steering_suspension():
  from blink_source import automatic_control_allowed
  from test_blinker import Vehicle
  sm=Vehicle(speed=0.,engaged=False)
  cs, cc, ss = sm['carState'], sm['carControl'], sm['selfdriveState']
  cs.standstill = True
  assert automatic_control_allowed(cs, cc, ss, True, True)
  assert automatic_control_allowed(cs, cc, ss, True, False)
  assert not automatic_control_allowed(cs, cc, ss, False, False)
  cs.vEgo, cs.standstill = 1., False
  assert automatic_control_allowed(cs, cc, ss, True, False)
  assert automatic_control_allowed(cs, cc, ss, True, True)


@pytest.mark.parametrize('direction,angle', [('left',-60.),('right',60.)])
def test_automatic_wrong_direction_never_completes(direction,angle):
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  args=(1,True,11.,direction,'turn '+direction,'none')
  assert a.update(11,*args)
  assert a.update(12,*args,speed=3.,angle=angle)
  assert a.update(13,*args,speed=3.,angle=0.)
  assert a.update(14,*args,speed=3.,angle=0.)


@pytest.mark.parametrize('values', [{'angle': float('nan')}, {'speed': float('inf')}])
def test_automatic_invalid_motion_cancels_without_replay(values):
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  args=(1,True,11.,'left','turn left','none')
  assert a.update(11,*args)
  assert a.update(12,*args,**values) is None
  assert a.update(13,*args) is None


def test_stop_mid_turn_does_not_complete_and_repeated_cue_does_not_reset_progress():
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  args=(1,True,11.,'left','turn left','none')
  assert a.update(11,*args)
  assert a.update(12,*args,speed=3.,angle=60.,heading=-.5)
  assert a.update(13,*args,speed=0.,angle=0.,heading=-.5)
  assert a.update(73,*args,speed=0.,angle=0.,heading=-.5)
  assert a.update(74,1,True,74.,'left','turn left','none',speed=3.,angle=5.,heading=-.5)
  assert a.update(74.41,1,True,74.,'left','turn left','none',speed=3.,angle=5.,heading=-.5) is None


def test_departure_steering_correction_without_body_rotation_is_not_turn_completion():
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  args=(1,True,11.,'left','turn left','none')
  assert a.update(11,*args)
  assert a.update(12,*args,speed=1.5,angle=49.,heading=-.03)
  assert a.update(13,*args,speed=2.,angle=-5.,heading=-.04)
  assert a.update(14,*args,speed=3.,angle=-5.,heading=-.04)
  assert a.update(15,*args,speed=5.,angle=100.,heading=-.8)
  assert a.update(16,*args,speed=5.,angle=5.,heading=-1.5)
  assert a.update(16.41,*args,speed=5.,angle=5.,heading=-1.5) is None


@pytest.mark.parametrize('fault',['stale','future','invalid','dead','inputs','sensors','posenet','orientation','nan'])
def test_turn_heading_rejects_unhealthy_pose(fault):
  from blink_source import turn_heading
  from test_blinker import Vehicle
  from types import SimpleNamespace as NS
  sm=Vehicle()
  sm.services.append('livePose')
  sm['livePose']=NS(inputsOK=True,sensorsOK=True,posenetOK=True,orientationNED=NS(valid=True,z=.1))
  sm.recv_time['livePose']=10.
  sm.valid['livePose']=sm.alive['livePose']=True
  assert turn_heading(sm,10.1)==.1
  if fault=='stale':
    sm.recv_time['livePose']=9.
  elif fault=='future':
    sm.recv_time['livePose']=11.
  elif fault=='invalid':
    sm.valid['livePose']=False
  elif fault=='dead':
    sm.alive['livePose']=False
  elif fault in ('inputs','sensors','posenet'):
    setattr(sm['livePose'],fault+'OK',False)
  elif fault=='orientation':
    sm['livePose'].orientationNED.valid=False
  else:
    sm['livePose'].orientationNED.z=float('nan')
  assert turn_heading(sm,10.1) is None


@pytest.mark.parametrize('direction,start,turn', [('right',3.,-2.8),('left',-3.,2.8)])
def test_automatic_heading_wrap_and_stop_drift(direction,start,turn):
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none',heading=start)
  args=(1,True,11.,direction,'turn '+direction,'none')
  assert a.update(11,*args,heading=start)
  sign=1 if direction=='left' else -1
  assert a.update(12,*args,speed=3.,angle=60*sign,heading=turn)
  assert a.update(13,*args,speed=3.,angle=5*sign,heading=turn)
  assert a.update(13.41,*args,speed=3.,angle=5*sign,heading=turn) is None


def test_heading_drift_while_stopped_is_not_turn_progress():
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,1,True,0.,'none','none','none')
  args=(1,True,11.,'left','turn left','none')
  assert a.update(11,*args)
  assert a.update(12,*args,angle=60.,heading=-.6)
  assert a.update(13,*args,speed=3.,angle=60.,heading=-.6)
  assert a.update(14,*args,speed=3.,angle=0.,heading=-.6)
  assert a.update(15,*args,speed=3.,angle=0.,heading=-.6)


def test_missing_heading_cancels_turn_without_blocking_lane_mode():
  from blink_policy import AutomaticSignals
  a=AutomaticSignals()
  a.update(10,2,True,0.,'none','none','none')
  args=(2,True,11.,'left','turn left','none')
  assert a.update(11,*args)
  assert a.update(12,*args,heading=None) is None
  assert a.update(13,*args,heading=0.) is None
  assert a.update(14,2,True,11.,'left','fork left','none','left',heading=None)==('lane','left')


@pytest.mark.parametrize('kick', [False, True])
@pytest.mark.parametrize('initial_ack', [False, True])
@pytest.mark.parametrize('peer_after', ['driver_override', 'stale', 'error', 'guard_expired'])
def test_tbt_source_preserves_confirmed_hold_through_receiver_override(monkeypatch, initial_ack, peer_after, kick):
  import blink_source as source
  from opendbc.car.hyundai.values import HyundaiSafetyFlags
  import json
  import types
  from contextlib import nullcontext
  from types import SimpleNamespace as NS
  from test_blinker import Vehicle
  from openpilot.selfdrive.carrot.bluetooth import model

  clock, sent, leases = [10.], [], []
  received = set()
  sm = Vehicle(speed=5.)
  sm['carState'].steeringPressed = False
  sm['carState'].steeringTorque = 0.
  sm['modelV2'] = NS(meta=NS(desire='none', autoTurnSignal='none', autoTurnSignalLaneChange=False))
  sm['carrotMan'] = NS(atcType='none', xDistToTurn=40)
  sm['livePose'] = NS(inputsOK=True, sensorsOK=True, posenetOK=True, orientationNED=NS(valid=True, z=0.))
  sm.services = list(sm)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)

  def tick(_):
    index = len(sent)
    clock[0] = 10. + index*.05
    sm.recv_time = dict.fromkeys(sm, clock[0])
    sm['selfdriveState'].atcTurnStartMonoTime = 10050000000 if index else 0
    sm['selfdriveState'].atcTurnDirection = 'left' if index else 'none'
    sm['carrotMan'].atcType = 'turn left' if index else 'none'
    sm['carState'].leftBlinker = index >= 3
    sm['carState'].steeringAngleDeg = 60. if 60 <= index < 70 else 20.1 if 70 <= index < 80 else 0.
    sm['livePose'].orientationNED.z = -.5 if index >= 60 else 0.

  def receive(_):
    index = len(sent)
    received.add(index)
    if index == 100:
      return b''
    hold = sent[-1]['hold'] if sent else None
    state = 'waiting' if 4 <= index < 8 and initial_ack else 'sending'
    if index >= 8:
      state = peer_after if peer_after != 'stale' else 'waiting'
    return wire.feedback({'stamp': 10.+index*.05 - (1. if index >= 8 and peer_after == 'stale' else 0.),
      'state': state, 'accepted_id': hold['id'] if hold and initial_ack and 4 <= index < 8 else None}, kick)

  sm.update = tick
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', NS(Params=lambda: NS(
    get=lambda _: b'cp', get_int=lambda key: 1 if key in ('AutoBlinkerControl','AutoTurnControl') else 0,
    get_bool=lambda key: key == 'AlwaysLateral')))
  from tools.jetlink import indicator_test_io as wire
  monkeypatch.setitem(sys.modules, 'openpilot.cereal', NS(messaging=NS(SubMaster=lambda _: sm, PubMaster=wire.capture(leases.append)),
    car=NS(CarParams=NS(from_bytes=lambda _: nullcontext(NS(carFingerprint='PROTOCOL_MATCHED_CAR',
      brand='hyundai', passive=False, openpilotLongitudinalControl=True, extFlags=1 << 19,
      safetyConfigs=[NS(safetyParam=HyundaiSafetyFlags.CANFD_BLINKER_KICK)]))))))
  sock = NS(setblocking=lambda _: None, recv=receive, send=lambda raw: sent.append(wire.command(raw, kick)))
  monkeypatch.setattr(source.socket, 'socket', lambda **kw: sock)
  monkeypatch.setattr(source.select, 'select', lambda *args: ([sock] if len(sent) not in received else [], [], []))
  monkeypatch.setattr(source.time, 'monotonic', lambda: clock[0])
  monkeypatch.setattr(source.time, 'sleep', lambda _: None)
  monkeypatch.setattr(model, 'read_json', lambda *args: {})
  monkeypatch.setattr(model, 'config', dict)
  monkeypatch.setattr(model, 'atomic_json', lambda *args: None)
  source.main(0, kick=kick)
  assert len(leases) == 100
  assert all(not record['events'] for record in sent)
  if initial_ack and peer_after == 'driver_override' and not kick:
    assert all(value['direction'] == 'left' and value['override'] for value in leases[8:80])
    assert len({record['hold']['id'] for record in sent[1:80]}) == 1
  else:
    assert all(value['direction'] is None for value in leases[8:])
  assert all(value['direction'] is None for value in leases[80:])
  assert all(record['turn_phase'] == 'approach' for record in sent[8:60])


@pytest.mark.parametrize('fault', ['busy', 'stale', 'restart'])
def test_voice_hold_never_rejoins_same_request(fault):
  from types import SimpleNamespace as NS
  from blink_voice import VoiceLaneSignal
  source = VoiceLaneSignal()
  cs = NS(leftBlinker=False, rightBlinker=False)
  meta = NS(assistantLaneSignalId='', assistantLaneSignalRoute=source.route, laneChangeDirection='left', laneChangeState='preLaneChange')
  def select(busy=False):
    return source.select(meta, cs, allowed=True, peer_ready=True, hold=None, busy=busy)
  assert select() is None
  meta.assistantLaneSignalId = 'a'*43
  assert select() == ('lane', 'left')
  if fault == 'busy':
    assert select(busy=True) is None
  elif fault == 'stale':
    assert source.select(None, cs, allowed=False, peer_ready=False, hold=None, busy=True) is None
  else:
    source = VoiceLaneSignal()
  assert select() is None

@pytest.mark.parametrize('direction,bit', [('left',1), ('right',2)])
def test_b1_voice_uses_receiver_lamps_when_vehicle_port_has_none(direction, bit):
  from types import SimpleNamespace as NS
  from blink_voice import VoiceLaneSignal
  source = VoiceLaneSignal()
  cs = NS(leftBlinker=False, rightBlinker=False)
  meta = NS(assistantLaneSignalId='', assistantLaneSignalRoute=source.route, laneChangeDirection=direction, laneChangeState='preLaneChange')
  def select():
    return source.select(meta, cs, allowed=True, peer_ready=True, hold=None, busy=False)
  assert not select()
  meta.assistantLaneSignalId = 'a'*43
  assert select() == ('lane',direction)
  hold = {'id':'hold:1','source':'lane','direction':direction}
  assert source.bind(hold)
  for lamps in (0,1,2,3):
    assert source.confirmed(hold, hold['id'], {'accepted_id':hold['id'],'lamps':lamps}, cs) == (lamps == bit)
  assert not source.confirmed(hold, None, {'accepted_id':None,'lamps':bit}, cs)
  setattr(cs, ('right' if direction=='left' else 'left')+'Blinker', True)
  assert not source.confirmed(hold, hold['id'], {'accepted_id':hold['id'],'lamps':bit}, cs)


@pytest.mark.parametrize('fault', ['passive', 'longitudinal', 'contract', 'protocol', None])
def test_hold_capability_is_protocol_based(fault):
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.carrot.bluetooth.physical import native_hold_supported, lease_value
  cp = NS(brand='other' if fault == 'protocol' else 'hyundai', passive=fault == 'passive',
          openpilotLongitudinalControl=fault != 'longitudinal', extFlags=0 if fault == 'contract' else 1 << 19,
          carFingerprint='ANY_MATCHING_CAR')
  assert native_hold_supported(cp) == (fault is None)
  record = dict(stamp=10., mode=1, fingerprint=cp.carFingerprint, direction='right', override=True)
  assert lease_value(record, 10.1, cp.carFingerprint) == 3
  assert lease_value(record, 10.1, 'PREVIOUS_CAR') == 0
