import assert from 'node:assert/strict';
import test from 'node:test';
import { inflateSync } from 'node:zlib';
import { FramedLog } from '../apps/web/src/device/logs/replay/framing.ts';
import { tripSignal } from '../apps/web/src/device/logs/trip/decode.ts';

/* Synthetic far-pointer stream. Regenerate from the repository root:
from openpilot.cereal import log
import base64, zlib
raw = bytearray()
def emit(ms, **fields):
  t = 12_345_678_900_000_001 + ms * 1_000_000
  raw.extend(log.Event.new_message(num_first_segment_words=1, logMonoTime=t, **fields).to_bytes())
emit(0, carParams=dict(steerRatio=15.5, wheelbase=2.75))
emit(1, selfdriveState=dict(enabled=True, active=False))
emit(2, carState=dict(vEgo=10, gearShifter='drive', steeringPressed=True, gasPressed=True, yawRate=-0.25,
                      aEgo=3, steeringAngleDeg=5, buttonEvents=[dict(type='lkas', pressed=True), dict(type='cancel')]))
emit(3, selfdriveState=dict(enabled=True, active=True))
emit(4, carState=dict(vEgo=-0.1, gearShifter='park', standstill=True, brakePressed=True, aEgo=-3.5,
                      buttonEvents=[dict(type='cancel', pressed=True)]))
emit(5, selfdriveState=dict(enabled=False))
emit(6, onroadEvents=[dict(name=n) for n in ['stockFcw', 'fcw', 'ldw', 'driverUnresponsive3']])
emit(7, onroadEvents=[dict(name='driverDistracted1'), dict(name='stockFcw')])
emit(8, onroadEvents=[])
emit(9, onroadEvents=[dict(name='tooDistracted'), dict(name='fcw')])
emit(10, valid=False, onroadEvents=[])
emit(11, valid=False, carState=dict(vEgo=90))
emit(12, carState=dict(vEgo=float('nan')))
emit(13, controlsState=dict(deprecated=dict(enabled=True)))
print(base64.b64encode(zlib.compress(raw)).decode())
*/
const stream = inflateSync(Buffer.from(
  'eJxjYmBgYARiFiBWBGImKJ8BzGZkYCyNiA25o83gDBeDYBAQYuBjwA4MHCB0hSMOBcMGwMILFH4cDJjh57g9HRx+DUjqYeHHwsCM' +
  'pJo0ANMJslcHSiO7B2Z/488ysP2iWOyXBcefAjiOWOGiCxwQtjhA2Q37yHLkEAAgXzPTwFxQHIgzQNIEIxizQWVY4fbiSzcHrdsI' +
  'pBvyXI2ebmCmYOT7uql4083ZM2f2gthcWNNvwgGyHDeEAC3TDT8DJH4g6Ya49OJ4YAmB9EIeQLaXDYu9jUxbwPa2oNkLUqMOxAJQ' +
  'tjVUHlYhmEJpNSz2sGCx56DLYZz2IOczRai8NRZzmbCYy9h+Cae57FAxRiLc53jyIVHu00ULB0Lua+T+CDWXkWj36WALP1+GOEh+' +
  'RjUHBCD1wBYnhlFAdUAoXhgn8Mfhr58P1NPTvSMFIMeLPAOW/HxJDhwvbEjqYfEiARelPiCvNUh7AABTMEAF',
  'base64',
));

function read(bytes) {
  const frames = new FramedLog();
  const result = [];
  for (let i = 0; i < bytes.length; i += 19) {
    frames.push(bytes.subarray(i, i + 19), event => {
      const signal = tripSignal(event);
      if (signal) result.push(signal);
    });
  }
  frames.finish();
  return result;
}

test('L03 keeps every valid trip reading, including short peaks and warning resets', () => {
  const signals = read(stream);
  assert.deepEqual(signals.map(s => s.time),
    Array.from({ length: 10 }, (_, ms) => 12_345_678_900_000_001n + BigInt(ms) * 1_000_000n));
  assert.deepEqual(signals.map(({ time, ...fields }) => fields), [
    { type: 'params', steerRatio: 15.5, wheelbase: 2.75 },
    { type: 'control', enabled: true, active: false },
    {
      type: 'car', speed: 10, accel: 3, steeringDeg: 5, yawRate: -0.25, drivingGear: true,
      standstill: false, steeringPressed: true, gasPressed: true, brakePressed: false,
    },
    { type: 'control', enabled: true, active: true },
    {
      type: 'car', speed: 0, accel: -3.5, steeringDeg: 0, yawRate: 0, drivingGear: false,
      standstill: true, steeringPressed: false, gasPressed: false, brakePressed: true,
    },
    { type: 'control', enabled: false, active: false },
    { type: 'warnings', fcw: true, ldw: true, distracted: true },
    { type: 'warnings', fcw: true, ldw: false, distracted: true },
    { type: 'warnings', fcw: false, ldw: false, distracted: false },
    { type: 'warnings', fcw: true, ldw: false, distracted: true },
  ]);
});

test('L03 checks the list tag, declared extent and element stride within its segment', () => {
  // log.Event.new_message(logMonoTime=123, onroadEvents=[dict(name='fcw')]).to_bytes()
  const frame = Buffer.from(
    '000000000600000000000000020001007b000000000000008400000000000000' +
    '010000000f00000004000000010000004100000000000000', 'hex');
  const expected = [{ type: 'warnings', time: 123n, fcw: true, ldw: false, distracted: false }];
  assert.deepEqual(read(frame), expected);
  for (const [offset, value] of [
    [32, 0], [32, 5], [36, 14], [36, 7], [36, 23], [40, 5], [40, 8], [44, 0], [44, 0x10001],
  ]) {
    const bad = Buffer.from(frame);
    bad.writeUInt32LE(value, offset);
    assert.throws(() => read(Buffer.concat([bad, frame])), /Invalid|Expected/);
  }

  // Split off the list into segment 2 via a double-far landing pad in segment 1.
  const split = Buffer.alloc(16 + (4 + 2 + 2) * 8);
  split.set([2, 0, 0, 0, 4, 0, 0, 0, 2, 0, 0, 0, 2]);
  split.set(frame.subarray(8, 32), 16);
  split.set([6, 0, 0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 2], 40);
  split.set(frame.subarray(32), 56);
  assert.deepEqual(read(split), expected);
  split.writeUInt32LE(5, 56); // a double-far tag must have zero offset
  assert.throws(() => read(split), /Invalid/);
});
