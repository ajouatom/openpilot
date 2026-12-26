import sys, json
from pathlib import Path
car = host = Path(__file__).resolve().parents[2]
jl = Path('third_party/jetlink/jetlink')
def read(p):
 return p.read_text('utf8')
import numpy as np,pytest
from jetlink import parallax_wire as px, view_wire as vw
from jetlink.server.session import Session
from jetlink.spec import ModelSpec
from types import SimpleNamespace as NS
from unittest.mock import MagicMock
import importlib.util
m=importlib.util.spec_from_file_location('jetlink.client',car/jl/'client.py')
cl=importlib.util.module_from_spec(m)
sys.modules[m.name]=cl
m.loader.exec_module(cl)

@pytest.mark.parametrize('offer,allow,mapped',[(x,y,z) for x in (True,False) for y in (True,False) for z in (True,False)])
def test_hello(monkeypatch,offer,allow,mapped):
 monkeypatch.setattr(px,'V8',True)
 monkeypatch.setattr(px,'CAPABILITY',px.NOO_CAPABILITY)
 monkeypatch.setattr(px,'WIRE',px.PIXELS.stop)
 t=NS(protocol_version=2,send=MagicMock())
 t.protocol_version=2
 fake=MagicMock()
 fake.shadow_view_sink=MagicMock() if allow else None
 fake.backend.describe.return_value={}
 fake.telemetry.read.return_value={}
 fake.status.return_value={'state':'ready'}
 fake.loaded_sha.return_value=None
 fake.cache.inventory.return_value=[]
 fake.sleep_after=0
 server=Session(t,fake)
 samples=[]
 def pull(fid):
  samples.append(fid)
  return vw.encode(fid,*(np.full(shape,111,'u1') for shape in vw.SHAPES))
 cli=cl.JetlinkClient(t,name='test',shadow_view_source=pull if offer else None)
 def hello(kind,seq,msg):
  packet=NS(seq=seq,payload=json.dumps(msg).encode())
  server._greet(packet)
  server.on_hello(packet)
 def reply(kind,seq,resp):
  cli._expect=lambda *_:NS(payload=json.dumps(resp).encode())
 t.send_json=hello
 server._send_json=reply
 cli.hello()
 assert cli._views_negotiated==(offer and allow)
 spec=cli.spec=ModelSpec.from_dict(json.loads(read(host/'openpilot/selfdrive/modeld/model_catalog/parallax.json')))
 data=np.zeros(spec.wire_packed_nelem,'f4')
 sample=data[spec.packed_nelem:]
 sample[:px.MOTION]=px.motion(2,0.,0.,False,False,306,1234567)
 if mapped:
  sample[px.ROUTE]=1
  sample[px.PIXELS]=np.arange(32768)
 original=data.copy()
 cli.infer_begin(np.zeros(spec.warped_shape,'u1'),data,306)
 _,_,pieces=t.send.call_args.args
 frame=b''.join(pieces)
 assert len(frame)<1<<20
 assert samples==([305] if offer and allow else [])
 q=MagicMock()
 policy=MagicMock()
 captured=[]
 def stock(wire,inputs):
  np.testing.assert_array_equal(wire,original[spec.packed_nelem:])
  return {'outputs':np.zeros(spec.output_nelem,'f4')},((2,None),None)
 policy.run_stock=stock
 policy.reply.return_value=np.zeros(px.REPLY,'f4')
 loaded=NS(spec=spec,policy=policy,engine=NS(last_gpu_us=5000),queues=q,host_inputs={'traffic_convention':np.array([1.,0.])})
 server._send=lambda *args,**kwargs:captured.append(args)
 server._infer(loaded,NS(seq=3,payload=memoryview(frame)))
 assert policy.reply.called and len(captured)==1
 if allow:
  assert fake.shadow_view_sink.offer.called==offer
  if offer: assert vw.decode(305,fake.shadow_view_sink.offer.call_args.args[3])[2].shape==(80,384)
 np.testing.assert_array_equal(original,data)
