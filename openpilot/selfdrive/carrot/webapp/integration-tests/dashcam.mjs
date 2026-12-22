import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import { mkdirSync, readFileSync, unlinkSync, utimesSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const route = '00000010--0000000001';
const older = ['0000000f--ffffffffff', '2026-01-01--00-00-00', '2025-12-31--23-59-59'];
const routes = 'logs/routes';
const segments = routes + '/' + route + '/segments';
const recent = 'logs/recent';
const start = 1700000000;
const first = route + '--0';
const tail = route + '--103';

function recording(root, name, end, file = 'rlog.zst') {
  const dir = join(root, 'realdata', name);
  mkdirSync(dir, { recursive: true });
  const path = join(dir, file);
  writeFileSync(path, 'fixture');
  utimesSync(path, end, end);
}

function prepareMedia(root) {
  const probe = spawnSync('sh', ['-c', 'command -v ffmpeg'], { encoding: 'utf8' });
  if (probe.status !== 0) {
    assert.ok(!process.env.GITHUB_ACTIONS, 'FFmpeg is required for the dashcam integration test on CI');
    return false;
  }
  const ffmpeg = probe.stdout.trim();
  const clip = join(root, 'realdata', first, 'qcamera.mp4');
  execFileSync(ffmpeg, ['-v', 'error', '-nostdin', '-f', 'lavfi', '-i', 'color=blue:s=320x180:r=10:d=4',
    '-c:v', 'mpeg4', '-threads', '1', clip], { timeout: 10000 });
  utimesSync(clip, start + 60, start + 60);
  writeFileSync(join(root, 'ffmpeg'), ffmpeg);
  return true;
}

async function verifyImages(api, url) {
  for (const [kind, mime, prefix, suffix] of [
    ['thumbnail', 'image/jpeg', 'ffd8ff', 'ffd9'], ['preview', 'image/gif', '474946383961', '3b'],
  ]) {
    const path = 'logs/' + kind + '/';
    const response = await fetch(url + '/api/v1/' + path + first, { signal: AbortSignal.timeout(15000) });
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('content-type'), mime);
    const bytes = Buffer.from(await response.arrayBuffer());
    assert.ok(bytes.length > 100);
    assert.equal(bytes.toString('hex', 0, prefix.length / 2), prefix);
    assert.equal(bytes.subarray(-suffix.length / 2).toString('hex'), suffix);
    await api(path + route + '--1', 'GET', undefined, 404);
  }
  await api('logs/thumbnail/' + tail, 'GET', undefined, 503); // Corrupt TS
}

export async function verifyDashcam(root, host) {
  const state = join(root, 'data/state/dashcam_read_state.json');
  const saved = JSON.stringify({ version: 1, recentSegment: first, updatedAt: start });
  writeFileSync(state, saved);
  // Older routes have newer file timestamps, so only creation order is correct.
  for (const name of older) recording(root, name + '--0', start + 10000);
  for (let i = 0; i <= 103; i++) recording(root, route + '--' + i, start + 60 * (i + 1));
  recording(root, tail, start + 6240, 'qcamera.ts');
  const lock = join(root, 'realdata', tail, 'rlog.lock');
  writeFileSync(lock, '');
  await host('read', async api => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['read_dashcam_routes', 'read_dashcam_segments', 'read_dashcam_recent'])
      assert.ok(features.includes(name), name);
    for (const name of ['mark_dashcam_recent', 'dashcam_thumbnail', 'dashcam_preview'])
      assert.ok(!features.includes(name), name);
    assert.deepEqual(await api(recent), { segment: first });
    await api(recent, 'PATCH', { segment: route + '--1' }, 503);
    await api('logs/thumbnail/' + first, 'GET', undefined, 503);
  });
  assert.equal(readFileSync(state, 'utf8'), saved);
  const media = prepareMedia(root);
  await host('full', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    assert.ok(features.includes('mark_dashcam_recent'));
    for (const name of ['dashcam_thumbnail', 'dashcam_preview']) assert.equal(features.includes(name), media);
    const page = await api(routes + '?offset=0&limit=2');
    const more = await api(routes + '?offset=2&limit=2');
    assert.equal(page.total, 4);
    assert.equal(page.items.length, 2);
    assert.ok(page.revision && page.revision === more.revision);
    assert.deepEqual([...page.items, ...more.items].map(item => item.route), [route, ...older]);
    assert.equal(page.items[0].count, 103);
    assert.equal(page.items[0].start, start);
    assert.equal(page.items[0].end, start + 6180);
    const asc = await api(segments + '?offset=100&limit=100&order=asc');
    assert.equal(asc.total, 103);
    assert.deepEqual(asc.items.map(item => item.index), [100, 101, 102]);
    const desc = await api(segments + '?offset=91&limit=4&order=desc');
    assert.deepEqual(desc.items.map(item => item.index), [11, 10, 9, 8]);
    for (const path of [routes + '?offset=0&limit=0', segments + '?offset=0&limit=101&order=asc'])
      await api(path, 'GET', undefined, 400);
    await api(recent, 'PATCH', { segment: '../' + first }, 400);
    await api(recent, 'PATCH', { segment: tail }, 404);
    if (media) await api('logs/thumbnail/' + tail, 'GET', undefined, 404);
    assert.equal(readFileSync(state, 'utf8'), saved);

    // Removing only the nested lock leaves the realdata root mtime unchanged.
    unlinkSync(lock);
    const refreshed = await api(segments + '?offset=0&limit=1&order=desc');
    assert.equal(refreshed.total, 104);
    assert.notEqual(refreshed.revision, asc.revision);
    assert.deepEqual(refreshed.items, [{ segment: tail, index: 103, start: start + 6180, end: start + 6240, video: true }]);
    assert.deepEqual(await api(recent, 'PATCH', { segment: tail }), { segment: tail });
    if (media) await verifyImages(api, url);
  });
  const persisted = JSON.parse(readFileSync(state, 'utf8'));
  assert.equal(persisted.version, 1);
  assert.equal(persisted.recentSegment, tail);
  assert.ok(Number.isInteger(persisted.updatedAt) && persisted.updatedAt > start);
  await host('read', async api => assert.deepEqual(await api(recent), { segment: tail }));
}
