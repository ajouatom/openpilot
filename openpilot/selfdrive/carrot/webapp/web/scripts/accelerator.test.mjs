import assert from 'node:assert/strict';
import test from 'node:test';
import { acceleratorState } from '../apps/web/src/device/system/accelerator.ts';

const gpu = values => ({ gpu: { seen: false, ...values }, jetson_fresh: false });

test('only a live reading calls an accelerator connected or disconnected', () => {
  assert.deepEqual(acceleratorState(gpu({ connected: true })), { kind: 'eGPU', connected: true });
  assert.deepEqual(acceleratorState(gpu({ active: true })), { kind: 'eGPU', connected: true });
  assert.deepEqual(acceleratorState(gpu({ connected: false, seen: true })), { kind: 'eGPU', connected: false });
  assert.deepEqual(acceleratorState({ ...gpu({ connected: false, seen: true }), jetson_fresh: true }), { kind: 'Jetson', connected: true });
  // Remembered hardware without a live reading, never attached hardware, no answer.
  for (const data of [gpu({ seen: true }), gpu({ connected: null, seen: true }), gpu({ connected: false }), undefined])
    assert.equal(acceleratorState(data), undefined);
});
