import assert from 'node:assert/strict';
import test from 'node:test';
import { AUDIO_SINK, carDevices } from '../apps/web/src/device/bluetooth/car.ts';

test('the car list puts speakers first and leaves out only the B1 board', () => {
  const device = (address, name, rest = {}) => ({ address, name, paired: false, connected: false, uuids: [], ...rest });
  const list = carDevices([
    device('05', '05-05-05-05-05-05'), device('04', 'Phone'), device('03', 'Remote', { paired: true }),
    device('02', 'Carrot-B1', { uuids: [AUDIO_SINK] }), device('01', 'IONIQ 5', { uuids: [AUDIO_SINK] }),
  ]);
  assert.deepEqual(list.map(item => item.address), ['01', '03', '04', '05']);
});
