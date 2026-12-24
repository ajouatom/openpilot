import assert from 'node:assert/strict';
import { mkdirSync, readdirSync, readFileSync, renameSync, statSync, unlinkSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';

const address = '12:34:56:78:9A:BC';
const ecu = '7E4';
const owner = 'a'.repeat(32);
const other = 'b'.repeat(32);
const watch = 'obd/watch';
const request = 'obd/request';
const read = { ecu, req: '220101' };
const cells = [4.06, ...Array(191).fill(null)];
const temperatures = [23, 22, ...Array(14).fill(null)];
const deterioration = [98.5, ...Array(31).fill(null)];
const tires = [[34.8, 32], [34.6, 32], [38.6, 29], [38.2, 29]];

function publish(dir, overrides = {}) {
  writeFileSync(join(dir, 'live.json'), JSON.stringify({
    time: Date.now() / 1000, mac: address, dongle: 'Test dongle', state: 'polling', connected: true,
    profile: 'ev', qps: 1.75, lastError: '', socBms: 72.5, battTempMin: 0,
    cellVoltages: cells, moduleTemps: temperatures, moduleDeterioration: deterioration, tires,
    dids: { '7E4:0101': ['0102ABCD', 0.5], '7B3:0101': ['FFFF', 1] }, ...overrides,
  }));
}

// Simulate obdd.serve claiming the oldest request and atomically publishing its response.
async function serve(dir, { ecu, req }, response) {
  for (let i = 0; i < 150; i++) {
    const file = readdirSync(dir).filter(name => name.startsWith('req_') && name.endsWith('.json')).sort()[0];
    if (file) {
      assert.match(file, /^req_[0-9a-f]{20}\.json$/);
      const id = file.slice(4, -5);
      const path = join(dir, file);
      assert.deepEqual(JSON.parse(readFileSync(path, 'utf8')), { ecu: parseInt(ecu, 16), req });
      unlinkSync(path);
      const temp = join(dir, '.res_' + id + '.json.tmp');
      writeFileSync(temp, JSON.stringify({ id, ...response }));
      renameSync(temp, join(dir, 'res_' + id + '.json'));
      return;
    }
    await delay(20);
  }
  assert.fail('No OBD queue request for ' + req);
}

async function verifyRequests(api, dir) {
  publish(dir);
  // Reject writes, other DTC services, unmapped DIDs, the wrong responder and unknown ECUs.
  for (const command of [
    { ecu, req: '2E0101AA' }, { ecu, req: '14FFFFFF' }, { ecu, req: '190A' },
    { ecu, req: '22C00B' }, { ecu: '7E0', req: '010C' }, { ecu: '123', req: '1902FF' },
  ]) await api(request, 'POST', command, 400);
  assert.deepEqual(readdirSync(dir), ['live.json']);

  for (const [command, response, expected] of [
    [read, { ok: true, hex: '0102ABCD' }, { ok: true, hex: '0102ABCD', error: '' }],
    [{ ecu, req: '1902FF' }, { ok: true, hex: 'FFC101002F' }, { ok: true, hex: 'FFC101002F', error: '' }],
    [{ ecu, req: '22F187' }, { ok: false, error: '응답 없음' }, { ok: false, hex: '', error: 'no_data' }],
    [{ ecu: '7E3', req: '010C' }, { ok: true, hex: '0FA0' }, { ok: true, hex: '0FA0', error: '' }],
  ]) {
    const [reply] = await Promise.all([api(request, 'POST', command), serve(dir, command, response)]);
    assert.deepEqual(reply, expected);
    assert.deepEqual(readdirSync(dir), ['live.json']);
  }
}

async function verifyWatch(api, dir) {
  publish(dir);
  const file = join(dir, 'watch.json');
  const active = await api(watch, 'POST', { ecu, owner });
  assert.equal(active.watching, ecu);
  assert.deepEqual(active.rows.map(row => row.did), active.ecus.find(item => item.ecu === ecu).dids);
  assert.deepEqual(active.rows[0], { did: '0101', hex: '0102ABCD', age: 0.5 });
  assert.deepEqual(active.rows[1], { did: '0102', hex: '', age: null });
  assert.deepEqual(JSON.parse(readFileSync(file, 'utf8')), { ecu: 0x7E4, owner });

  // Neither reading status nor closing a different view can refresh or release the heartbeat.
  const before = statSync(file, { bigint: true });
  const status = await api('obd');
  assert.equal(status.watching, '');
  assert.deepEqual(status.rows, []);
  await api(watch, 'POST', { ecu: '7B3', owner: other }, 409);
  await api(watch, 'POST', { ecu: '', owner: other });
  const after = statSync(file, { bigint: true });
  assert.equal(after.ino, before.ino);
  assert.equal(after.mtimeNs, before.mtimeNs);

  // The daemon still publishes after link loss. Only release is allowed.
  publish(dir, { connected: false, state: 'searching' });
  const offline = await api('obd');
  assert.equal(offline.running, true);
  assert.equal(offline.connected, false);
  await api(watch, 'POST', { ecu, owner }, 409);
  await api(request, 'POST', read, 409);
  assert.equal(statSync(file, { bigint: true }).ino, before.ino);
  const released = await api(watch, 'POST', { ecu: '', owner });
  assert.equal(released.watching, '');
  assert.deepEqual(released.rows, []);
  assert.deepEqual(readdirSync(dir), ['live.json']);
}

export async function verifyObd(root, host) {
  const dir = join(root, 'obd_diag');
  mkdirSync(dir);
  writeFileSync(join(root, 'params/d/ObdBleAddress'), address);
  writeFileSync(join(root, 'params/d/IsOnroad'), '1');
  const writes = ['watch_obd_ecu', 'request_obd_read'];
  await host('read', async api => {
    const features = (await api('capabilities')).supported_features;
    assert.ok(features.includes('obd_status'));
    for (const feature of writes) assert.ok(!features.includes(feature), feature);
    publish(dir);
    const status = await api('obd');
    assert.equal(status.address, address);
    assert.ok(status.running && status.onroad && status.connected);
    assert.equal(status.profile, 'ev');
    assert.equal(status.mode01, '7E3');
    assert.equal(status.state, 'polling');
    assert.equal(status.dongle, 'Test dongle');
    assert.equal(status.qps, 1.75);
    assert.equal(status.values.socBms, 72.5);
    assert.equal(status.values.battTempMin, 0);
    assert.deepEqual(status.cells, cells);
    assert.deepEqual(status.temperatures, temperatures);
    assert.deepEqual(status.deterioration, deterioration);
    assert.deepEqual(status.tires, tires.map(([psi, temperature]) => ({ psi, temperature })));
    assert.ok(status.ident.includes('F187') && status.quick_ident.includes('F187'));
    await api(watch, 'POST', { ecu, owner }, 503);
    await api(request, 'POST', read, 503);
    assert.deepEqual(readdirSync(dir), ['live.json']);
  });

  await host('full', async api => {
    const features = (await api('capabilities')).supported_features;
    for (const feature of writes) assert.ok(features.includes(feature), feature);
    for (const override of [{ time: Date.now() / 1000 - 60 }, { mac: '12:34:56:78:9A:BD' }]) {
      publish(dir, override);
      const status = await api('obd');
      assert.equal(status.running, false);
      assert.equal(status.connected, false);
      assert.deepEqual(status.values, {});
      await api(watch, 'POST', { ecu, owner }, 409);
      await api(request, 'POST', read, 409);
      assert.deepEqual(readdirSync(dir), ['live.json']);
    }
    // Classic RFCOMM has no GATT device path. obdd explicitly publishes mac = "".
    publish(dir, { mac: '', dongle: 'Classic SPP' });
    const classic = await api('obd');
    assert.ok(classic.connected);
    assert.equal(classic.address, address);
    assert.equal(classic.dongle, 'Classic SPP');
    assert.equal(classic.values.socBms, 72.5);
    publish(dir, { mac: null });
    assert.equal((await api('obd')).connected, false);
    await verifyWatch(api, dir);
    await verifyRequests(api, dir);
  });
}
