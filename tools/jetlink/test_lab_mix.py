import os, math, tempfile, time, json
from pathlib import Path
from tools.jetlink.study.lab import view_mix as vm
from tools.jetlink.study.lab.wheel_comparison import WheelComparison
from tools.jetlink.study.lab.turn_readout import label
import pytest

@pytest.fixture(autouse=True)
def win_fs(monkeypatch):
 if os.name == 'nt':
  monkeypatch.setattr(vm, 'private', lambda path:path.mkdir(exist_ok=True))
  monkeypatch.setattr(os, 'O_NOFOLLOW', 0, raising=False)

def test_safety():
 with tempfile.TemporaryDirectory() as d:
  m=vm.ViewMix(Path(d)/'mail',None)
  def step(i,actual=0,stamp=0,flags=0,skew=0):
   t=10000000000+i*50000000
   return m.step((i,t+stamp,t+70000000,4.,-.01,0),i+4,actual,flags,skew)
  for i in range(40):
   t=10000000000+i*50000000
   assert vm.post(i,t,t-50000000,-.02,20,m.mail)
   v=step(i)
   assert 50<=v[2]<=75
   if i==0:assert v[2]==50 and v[0]==v[1]
  assert v[2]==75 and v[3]=='hold'
  assert step(40) is None and m.last is None # overwritten slot
  assert step(39,stamp=1) is None
  assert step(39,flags=128) is None
  assert step(39,skew=36) is None
  assert step(39,actual=math.nan) is None
  assert not vm.post(44,t,t,0.,20,m.mail)
  assert not vm.post(44,t,t-50000000,math.nan,20,m.mail)
  assert step(39)[2]==50
  assert not vm.post(44,t,t-50000000,.01,151,m.mail)
def test_off():
 with tempfile.TemporaryDirectory() as d:
  p=Path(d)/'view.json'
  w=WheelComparison(p)
  for i in range(10):
   t=10000000000+i*50000000
   w.step([i,t,t+50000000,5],[0,0,0,0,.01,.02],(0,3),time.monotonic())
  assert 'SIM50' in label(p.parent/'none',p)
  w.step([0,0,0,0],None,None,0)
  assert w.last is None and not w.pending
  stale=json.loads(p.read_text());stale['stamp']=0
  p.write_text(json.dumps(stale))
  assert label(p.parent/'none',p)==''
