import assert from 'node:assert/strict';
import { existsSync, readFileSync, symlinkSync, unlinkSync, utimesSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const path = 'navigation/destination';
const search = 'navigation/search';
const preview = 'navigation/map.png';
const previous = { latitude: 37, longitude: 127, place_name: 'Previous' };
const next = { latitude: 37.555, longitude: 126.972, place_name: '서울역' };

async function capabilities(api, full) {
  const features = (await api('capabilities')).supported_features;
  assert.ok(features.includes('read_destination'));
  for (const name of ['save_destination', 'search_destination', 'navigation_preview']) {
    assert.equal(features.includes(name), full, name);
  }
}

async function verifyPreview(api, url, shm) {
  const image = join(shm, 'carrot_nav_map.png');
  const status = join(shm, 'carrot_nav_status.json');
  const demand = join(shm, 'carrot_nav_web');
  // A one-pixel grayscale PNG, independent of any maps service.
  const png = Buffer.from('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAAAAAA6fptVAAAACklEQVR4nGNgAAAAAgABSK+kcQAAAABJRU5ErkJggg==', 'base64');
  async function check(reason, expected) {
    const response = await fetch(url + '/api/v1/' + preview, { signal: AbortSignal.timeout(5000) });
    assert.equal(response.status, expected ? 200 : 204);
    assert.equal(response.headers.get('X-Nav-Map-Status'), reason);
    assert.match(response.headers.get('Cache-Control'), /no-store/);
    if (expected) assert.equal(response.headers.get('Content-Type'), 'image/png');
    assert.deepEqual(Buffer.from(await response.arrayBuffer()), expected ?? Buffer.alloc(0));
  }

  assert.ok(!existsSync(demand));
  await check('waiting');
  assert.ok(existsSync(demand));
  writeFileSync(image, png);
  writeFileSync(status, JSON.stringify({ reason: 'position' }));
  await check('position');
  writeFileSync(status, JSON.stringify({ reason: 'ready' }));
  await check('ready', png);
  // The producer replaces the PNG before writing the next status.
  const previousStatus = new Date(Date.now() - 500);
  utimesSync(status, previousStatus, previousStatus);
  await check('waiting');
  const expired = new Date(Date.now() - 10000);
  utimesSync(image, expired, expired);
  await check('stale');

  unlinkSync(image);
  const target = join(shm, 'other.png');
  writeFileSync(target, png);
  symlinkSync(target, image);
  await api(preview, 'GET', undefined, 503);
}

export async function verifyDestination(root, runHost) {
  const shm = join(root, 'shm');
  const persistent = join(root, 'params/d/NavDestination');
  const waypoints = join(root, 'params/d/NavDestinationWaypoints');
  const temporary = join(shm, 'params/d/NavDestinationTemporary');
  writeFileSync(join(root, 'params/d/IsOnroad'), '1');
  writeFileSync(persistent, JSON.stringify(previous));
  writeFileSync(waypoints, '[[127,37]]');

  for (const mode of ['read', 'brightness']) {
    await runHost(mode, async api => {
      await capabilities(api, false);
      const state = await api(path);
      assert.deepEqual(state.destination, previous);
      await api(path, 'PATCH', { expected: state.revision, destination: next }, 503);
      await api(search, 'POST', { query: '서울' }, 503);
      await api(preview, 'GET', undefined, 503);
      assert.ok(!existsSync(join(shm, 'carrot_nav_web')));
      assert.deepEqual(await api(path), state);
    });
  }

  await runHost('full', async (api, url) => {
    await capabilities(api, true);
    const initial = await api(path);
    assert.match(initial.revision, /.+/);
    assert.deepEqual(initial, { destination: previous, distance_m: null, revision: initial.revision, key_configured: false, invalid_destination: false, has_waypoints: true });
    // No Mapbox key is installed in this fixture. Search must stop before making a request.
    assert.deepEqual(await api(search, 'POST', { query: '서울' }), { status: 'missing', results: [] });
    for (const body of [{ query: '역' }, { query: '서울', extra: true }]) {
      assert.equal((await api(search, 'POST', body, 400)).code, 'INVALID_REQUEST');
    }
    for (const edit of [{ latitude: 86 }, { longitude: -181 }, { extra: true }]) {
      const body = { expected: initial.revision, destination: { ...next, ...edit } };
      assert.equal((await api(path, 'PATCH', body, 400)).code, 'INVALID_REQUEST');
    }
    assert.deepEqual(await api(path), initial);

    // A different writer changed only the waypoints while this client was editing.
    writeFileSync(waypoints, '[[128,38]]');
    const change = { expected: initial.revision, destination: next };
    assert.equal((await api(path, 'PATCH', change, 409)).code, 'CONFLICT');
    assert.equal(readFileSync(waypoints, 'utf8'), '[[128,38]]');
    assert.equal(readFileSync(persistent, 'utf8'), JSON.stringify(previous));
    assert.ok(!existsSync(temporary));

    const current = await api(path);
    const saved = await api(path, 'PATCH', { expected: current.revision, destination: next });
    assert.notEqual(saved.revision, current.revision);
    assert.deepEqual(saved, { destination: next, distance_m: null, revision: saved.revision, key_configured: false, invalid_destination: false, has_waypoints: false });
    assert.equal(readFileSync(persistent, 'utf8'), '');
    assert.equal(readFileSync(waypoints, 'utf8'), '');
    assert.deepEqual(JSON.parse(readFileSync(temporary, 'utf8')), next);
    await api(path, 'PATCH', { expected: current.revision, destination: null }, 409);
    assert.deepEqual(await api(path), saved);

    // A current GPS fix gives a straight-line distance. An old one while driving does not.
    const position = join(shm, 'params/d/LastGPSPosition');
    writeFileSync(position, JSON.stringify({ latitude: 37.5663, longitude: 126.9779, bearing: 0 }));
    assert.equal(Math.round((await api(path)).distance_m / 100), 14);
    const old = new Date(Date.now() - 120_000);
    utimesSync(position, old, old);
    assert.equal((await api(path)).distance_m, null);
    unlinkSync(position);

    const cleared = await api(path, 'PATCH', { expected: saved.revision, destination: null });
    assert.notEqual(cleared.revision, saved.revision);
    assert.deepEqual(cleared, { ...saved, destination: null, revision: cleared.revision });
    assert.ok(!existsSync(temporary));
    assert.deepEqual(await api(path), cleared);
    writeFileSync(persistent, JSON.stringify(previous));
    writeFileSync(temporary, 'bad-json');
    const invalid = await api(path);
    assert.equal(invalid.invalid_destination, true);
    assert.equal(invalid.destination, null);
    const restored = await api(path, 'PATCH', { expected: invalid.revision, destination: null });
    assert.equal(restored.invalid_destination, false);
    assert.equal(restored.destination, null);
    assert.ok(!existsSync(temporary));
    assert.equal(readFileSync(persistent, 'utf8'), '');
    await verifyPreview(api, url, shm);
  });
  console.log('Destination access, offline search, route conflicts, cancellation and map preview passed');
}
