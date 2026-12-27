"""Local N0 replay in a low-priority child. No vehicle-output interface."""
import hashlib
import json
import os
from pathlib import Path
import select
import socket
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from own_tap import PACK, REQUEST
sys.path.insert(0, str(HERE))
from turn_window import Journal, Turns

LEASE = Path('/dev/shm/owner-n0-park')
STATUS = Path('/dev/shm/owner-n0-observer.json')
DEST = Path('/opt/carrot-jetlink/cache/owner-n0')
BUDGET = (.010, .013, .008, .009, .006, .012)
clock = time.monotonic


def lease():
  try:
    return 0 <= clock() - float(LEASE.read_text()) < .48
  except (ValueError, OSError):
    return False


def healthy():
  return (int(Path('/sys/class/thermal/thermal_zone0/temp').read_text()) < 70000 and
          int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0]) > 2000000)


def report(data):
  tmp = STATUS.with_suffix('.%s' % os.getpid())
  tmp.write_text(json.dumps(dict(data, updated=clock(), pid=os.getpid()), allow_nan=False))
  tmp.replace(STATUS)


def ck(value):
  if int(value[0]):
    raise RuntimeError(str(value))
  return value[1] if len(value)>1 else None


class Network:
  def __init__(self):
    global np, cu
    import numpy as np
    import tensorrt as trt
    from cuda.bindings import runtime as cu
    from openpilot.selfdrive.modeld.parallax.heads import v4
    from openpilot.selfdrive.modeld.parallax.context.n0 import N0Context
    base = Path(v4.__file__).parents[1]/'n0'
    assert base.is_relative_to(HERE)
    v4.use_package(base/'parallax_v4.npz', base/'parallax_v4.json')
    self.ctx = N0Context(max_bridge=0)
    self.head = v4.V4Head()
    self.log = trt.Logger(trt.Logger.ERROR)
    self.rt = trt.Runtime(self.log)
    self.st = ck(cu.cudaStreamCreateWithPriority(1,cu.cudaDeviceGetStreamPriorityRange()[1]))
    self.src = np.empty((2,12,128,256),np.uint8)
    self.out = np.empty((160,256),np.float32)
    sizes = [786432,4194304,1572864,327680,196608,163840]
    self.buf = [ck(cu.cudaMalloc(x)) for x in sizes]
    # Resolve the Python CUDA copy bindings during setup, before a live credit.
    self.src.fill(0)
    ck(cu.cudaMemcpyAsync(self.buf[0], self.src.ctypes.data, 4, cu.cudaMemcpyKind.cudaMemcpyHostToDevice, self.st))
    ck(cu.cudaMemcpyAsync(self.out.ctypes.data, self.buf[0], 4, cu.cudaMemcpyKind.cudaMemcpyDeviceToHost, self.st))
    ck(cu.cudaStreamSynchronize(self.st))
    self.contexts = []
    self.engines = []
    hashes = json.loads((HERE/'plans.json').read_text())
    for i in range(5):
      path = HERE/f's{i}.plan'
      data = path.read_bytes()
      if path.is_symlink() or path.stat().st_mode & 0o022 or hashlib.sha256(data).hexdigest()!=hashes[i]:
        raise ValueError('plan identity')
      engine = self.rt.deserialize_cuda_engine(data)
      self.engines.append(engine)
      ctx = engine.create_execution_context()
      self.contexts.append(ctx)
      assert engine.num_io_tensors==2
      for j in range(2):
        key = engine.get_tensor_name(j)
        index = i+int(engine.get_tensor_mode(key)==trt.TensorIOMode.OUTPUT)
        assert int(np.prod(engine.get_tensor_shape(key)))*np.dtype(trt.nptype(engine.get_tensor_dtype(key))).itemsize == sizes[index]
        assert ctx.set_tensor_address(key,int(self.buf[index]))
      time.sleep(.08)

  def step(self, k, row, prior):
    fid,eof,v,curv,mask,image = row
    if k==5:
      assert np.isfinite(self.out).all()
      self.ctx.blindspot = bool(mask&4),bool(mask&8)
      inputs = self.ctx.begin(fid,eof,v,curv,bool(mask&1),bool(mask&2))
      pred = None
      if inputs is not None:
        tokens,delta = self.ctx.side_inputs
        y = self.head.predict(*inputs,side_tokens=tokens,delta=delta,past=self.ctx.past_inputs,lamp_history=self.ctx.lamp_inputs)
        assert np.isfinite(y).all() and self.ctx.source_frame==fid-1
        blend = np.clip((5-v)/2,0,1)
        kappa = np.deg2rad(y[2]/2)*blend+(1-blend)*np.deg2rad(y[1])/max(1.,v)
        path = self.head.path(v)
        pred = dict(frame=fid,eof=eof,source=fid-1,v=v,observed_k=curv,n0_k=float(kappa),
                    xy_m=[np.interp([1,2,3],path[:,0],path[:,j]).tolist() for j in (1,2)])
      self.ctx.finish(None,None,self.out[:32].copy(),self.out[32:].copy(),None)
      return pred
    if k==0:
      self.src[:,:6]=np.frombuffer(image,np.uint8).reshape(2,6,128,256)
      self.src[:,6:]=np.frombuffer(prior,np.uint8).reshape(2,6,128,256)
      ck(cu.cudaMemcpyAsync(self.buf[0],self.src.ctypes.data,self.src.nbytes,cu.cudaMemcpyKind.cudaMemcpyHostToDevice,self.st))
    if not self.contexts[k].execute_async_v3(stream_handle=self.st):
      raise RuntimeError('TRT')
    if k==4:
      ck(cu.cudaMemcpyAsync(self.out.ctypes.data,self.buf[-1],self.out.nbytes,cu.cudaMemcpyKind.cudaMemcpyDeviceToHost,self.st))
    ck(cu.cudaStreamSynchronize(self.st))


def loop(sock, factory=Network):
  sock.setblocking(False)
  sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1024*1024)
  state=dict(frames=0, skips=0, overruns=0, captures=0, batches=0, forecasts=0, resets=0, stages=[0]*6)
  samples=[]
  net=None
  last=next_req=next_report=resume=0.
  writer=Journal(DEST)
  capture=Turns()
  frames=[]; pos=stage=event=0; parked=None
  written_eof=0
  try:
    while True:
      now=clock()
      testing=lease()
      if (last and now-last>1.5) or testing!=parked:
        if frames or capture.history or capture.pending:
          state['resets']+=1
          state['last_reset']='mode' if testing!=parked else 'input_gap'
        capture.clear()
        frames=[];last=pos=stage=next_req=0;parked=testing
        if net:net.ctx.reset()
      if now>=next_report:
        ok=healthy()
        if not ok:resume=now+5.
        report(dict(state,version=2,ready=net is not None,parked_test=testing,healthy=ok,
                    buffer=len(frames),pos=pos,stage=stage,samples=samples[-256:] if testing else [],
                    turns=capture.events,gaps=capture.gaps,evicted=capture.evicted,
                    pending=len(capture.pending),saved=writer.saved,failed=writer.failed,
                    journal_error=writer.error,queue_full=writer.full,queued=writer.queue.qsize()))
        next_report=now+.5
      if now>=next_req and now>=resume and ok:
        try:sock.send(REQUEST.pack(now,1+2*int(testing)))
        except BlockingIOError:pass
        next_req=now+.11
      if not select.select([sock],[],[],.07)[0]:continue
      packet=sock.recv(PACK.size+393217)
      if not packet:return
      t,sent,fid,eof,v,curv,mask,test=PACK.unpack_from(packet)
      if test!=testing or not ok or now<resume or not 0 <= clock()-sent < .005:
        state['skips']+=1
        continue
      if net is None:
        net=factory()
        continue
      last=clock()
      if len(packet)==PACK.size+393216:
        capture.add((fid,eof,v,curv,mask,packet[PACK.size:],sent),testing,bool(frames),len(frames))
        state['captures']+=1
      if not frames:
        if capture.pending:
          event,frames=capture.pending.popleft()
        elif capture.current and capture.current is not capture.started:
          event,frames=capture.events,capture.current
          capture.started=frames
        else:continue
        next_req=0
        net.ctx.reset()
        continue
      # Exactly one stage per fresh post-reply credit, including during a turn.
      start=clock()
      if start+BUDGET[stage] > t+.046 or start-sent>.004:
        state['skips']+=1
        continue
      row,phase=frames[pos]
      pred=net.step(stage,row[:6],frames[max(0,pos-1)][0][5])
      end=clock();ms=(end-start)*1e3
      state['stages'][stage]+=1
      if testing:
        samples.append([stage,round(ms,3),round((end-t)*1e3,3),int(pred is not None)])
        if len(samples)>512:del samples[:256]
      if pred is not None:
        if testing or row[1]>written_eof:
          state['forecasts']+=1
          state['last_lag_ms']=round((end-row[-1])*1e3,1)
          if not testing:
            writer.add(dict(pred,delay_ms=state['last_lag_ms'],turn=event,phase=phase,flags=row[4]))
            written_eof=row[1]
      stage+=1
      if end>t+.048:
        state['overruns']+=1
        resume=end+3.
        if state['overruns']>=3:
          report(dict(state,disabled='timing'))
          return
      if stage==6:
        pos+=1;stage=0;state['frames']+=1
        if pos==len(frames):
          state['batches']+=1
          frames=[];pos=0;next_req=0
          net.ctx.reset()
          if testing:resume=max(resume,end+.5)
  finally:
    writer.close()


if __name__=='__main__':
  os.umask(0o077)
  os.sched_setscheduler(0,os.SCHED_OTHER,os.sched_param(0))
  os.nice(min(15, 19-os.nice(0)))
  with socket.socket(fileno=int(sys.argv[1])) as sock:
    try:loop(sock)
    except (BrokenPipeError,ConnectionResetError):pass
    except Exception as e:
      report(dict(disabled=type(e).__name__,reason=str(e)[:160]))
      raise
