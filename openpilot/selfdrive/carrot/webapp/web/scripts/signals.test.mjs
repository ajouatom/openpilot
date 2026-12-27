import assert from 'node:assert/strict';
import test from 'node:test';
import { inflateSync } from 'node:zlib';
import { decodeLog } from '../apps/web/src/device/logs/replay/decompress.ts';
import { sampleAt, maxSampleAgeMs } from '../apps/web/src/device/logs/replay/data.ts';
import { series } from '../apps/web/src/device/logs/replay/panel-series.ts';
import { RecordedSignals } from '../apps/web/src/device/logs/replay/signals.ts';
import { TimelineBuilder, services } from '../apps/web/src/device/logs/replay/timeline.ts';
import { replayBzip2 } from './replay-fixture.mjs';

test('L02 reads compressed cereal data through the replay clock and borrowed frames', async () => {
  const signals = new RecordedSignals();
  const log = new TimelineBuilder(0, event => signals.push(event));
  await decodeLog(new Blob([replayBzip2]).stream(), 'bzip2', chunk => log.push(chunk));
  const samples = signals.finish(log.finish());
  assert.equal(samples.length, 40);
  assert.deepEqual(samples[20], {
    timeMs: 2000, speedKph: 54, steeringDeg: 5, accelMps2: 0, gear: 'D', setSpeedKph: 70,
    speedLimitKph: 60, engaged: true, followingGapLevel: 2, cutIn: false,
    lead: { distanceM: 8, relSpeedKph: 7.2, speedKph: 17 * 3.6 },
  });
  assert.equal(samples[2].speedKph, 36);
  assert.equal(samples[2].lead.relSpeedKph, -7.2);
  assert.equal(samples[14].accelMps2, 4);
  assert.equal(samples[14].steeringDeg, -4);
  assert.equal(sampleAt(samples, 1400), samples[14]);
  assert.equal(sampleAt(samples, 299), samples[2]);
  assert.equal(sampleAt(samples, -1), undefined);
  assert.equal(sampleAt(samples, 3901 + maxSampleAgeMs), undefined);
  const plot = series([samples[0], samples[1], samples[20], samples[21]], 'distance', 4000);
  assert.equal(plot.path.split('M').length - 1, 2, 'do not draw through missing observations');
  assert.equal(plot.min.timeMs, 2000);
});

/* Additional far-pointer fixtures generated at the repository root:
from openpilot.cereal import log
import base64,zlib
raw = bytearray()
def emit(ms, valid=True, **kw):
  t=12_345_678_900_000_000 + ms*1_000_000
  raw.extend(log.Event.new_message(num_first_segment_words=1,logMonoTime=t,valid=valid,**kw).to_bytes())
emit(-3000,carState=dict(vEgo=40))
emit(0,qRoadEncodeIdx=dict(frameId=12,segmentId=0,segmentNum=1))
emit(0,controlsState=dict(deprecated=dict(enabled=True,vCruiseCluster=89)))
emit(0,carrotMan=dict(activeCarrot=0,nRoadLimitSpeed=30))
emit(100,carState=dict(vEgo=0,steeringAngleDeg=float('nan'),gearShifter='park',vCruise=255,vCruiseCluster=255,pcmCruiseGap=4,cruiseState=dict(enabled=True,speed=15)))
emit(100,carrotMan=dict(activeCarrot=2,nRoadLimitSpeed=80,xSpdLimit=60))
emit(100,lateralPlan=dict(laneChangeState='preLaneChange',laneChangeDirection='right'))
emit(100,radarState=dict(leadOne=dict(status=False,dRel=25)))
emit(200,lateralPlan=dict(laneChangeState='laneChangeStarting',laneChangeDirection='left'))
emit(200,carrotNavi=dict(connected=True,speed=dict(roadLimitValid=True,roadLimitKph=90)))
emit(200,radarState=dict(leadOne=dict(status=True,dRel=float('nan'),vRel=5)))
emit(230,selfdriveState=dict(enabled=False,personality='relaxed',alertSound='none'))
emit(220,selfdriveState=dict(enabled=True,personality='standard',alertSound='radarCutin'))
emit(300,False,carState=dict(vEgo=1))
emit(850,carrotNavi=dict(connected=True,speed=dict(roadLimitValid=False,roadLimitKph=120)))
emit(1900,carrotMan=dict(activeCarrot=0,nRoadLimitSpeed=30))
print(base64.b64encode(zlib.compress(raw)).decode())
*/
const extra = inflateSync(Buffer.from(
  'eJxjYmBgYARiFiDWAWImKJ8BzAayxDtWBd/RZhCFi0EwCMgy8AFJBSeGUUB1AIsHULywM2CJl9KI2BBgvEQgqYfFCxsQ8yCZxchA' +
  'GCDbJ4/HPjYs9knARakPiHE7ZWATWekXObwkGXCHVyaSelh48TFwgWk5cp08CAAzA2q5wQwVxwiHML/kELzlBwzAdB2oJ89F9c4Q' +
  'DAEs5BlCNwAKA2aCqii3AxKqBY7oYjjTLTS+cKVbEDsAyrehqetpA5D9L8aA2//2SOph/udEKVWxA0a46oEFyPkTlPe4oOK4/MuDJA' +
  '/zASsDP8n20iNdowNOMHnCkYAyogDB9GHukklJ+mCiQ41GDEBOH6BYRo5/bP7NQpJngpvBzUCtGpqUdMMFtZORIYoqdiMDovMNNFy' +
  'Gfr6B1bcLHPCpJVSqIecbDgbM8Gr4xZsNCq8GJPUwM1lQfE5a+UnIXoaU0iz89kJUK5OYjpHtxdpvkrDKh7R7GDHshbR7GuwZRgHVA' +
  'bHlWkMu04TBWq4xMFRQxW50d+Bt92nMODec+ysAO0I7gQ==', 'base64'));

test('L02 drops stale pre-roll, validates sources and retains short recorded warnings', () => {
  const signals = new RecordedSignals();
  const log = new TimelineBuilder(1, event => signals.push(event));
  log.push(extra);
  const samples = signals.finish(log.finish());
  assert.deepEqual(samples.map(s => s.timeMs), [0, 100, 230, 300, 850, 1900]);
  assert.deepEqual(samples[0], { timeMs: 0, engaged: true, setSpeedKph: 89 });
  assert.deepEqual(samples[1], {
    timeMs: 100, speedKph: 0, gear: 'P', accelMps2: 0, setSpeedKph: 54,
    engaged: true, speedLimitKph: 80, followingGapLevel: 4, laneChange: 'none', lead: null,
  });
  assert.equal(samples[2].laneChange, 'left');
  assert.equal(samples[2].lead, undefined);
  assert.equal(samples[2].engaged, false);
  assert.equal(samples[2].cutIn, true);
  assert.equal(samples[2].followingGapLevel, 3);
  assert.equal(samples[2].speedLimitKph, 90);
  assert.equal(samples[3].speedKph, undefined);
  assert.deepEqual(samples[4], { timeMs: 850, speedLimitKph: 80, laneChange: 'left' });
  assert.deepEqual(samples[5], { timeMs: 1900 });
});

test('L02 accepts short old structs, ignores invalid data and caps output at 20 Hz', () => {
  const signals = new RecordedSignals();
  const timeline = { originNs: '1000000000', frames: [], durationMs: 1000 };
  const data = new DataView(new ArrayBuffer(8));
  const event = { discriminant: services.carState, logMonoTime: 1_000_000_000n, valid: false,
    payload: () => ({ data, child: () => undefined }) };
  signals.push(event);
  assert.deepEqual(signals.finish(timeline), []);
  for (let i = 999; i >= 0; i--) {
    data.setFloat32(0, i / 100, true);
    signals.push({ ...event, logMonoTime: event.logMonoTime + BigInt(i) * 1_000_000n, valid: true });
  }
  const samples = signals.finish(timeline);
  assert.equal(samples.length, 20);
  assert.deepEqual(samples[0], { timeMs: 49, speedKph: Math.fround(0.49) * 3.6 });
  assert.deepEqual(samples.at(-1), { timeMs: 999, speedKph: Math.fround(9.99) * 3.6 });
});
