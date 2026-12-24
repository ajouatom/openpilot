import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import { closeSync, mkdirSync, openSync, readdirSync, readFileSync, truncateSync, unlinkSync, utimesSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const route = '00000010--0000000001';
const older = ['0000000f--ffffffffff', '2026-01-01--00-00-00', '2025-12-31--23-59-59'];
const routes = 'logs/routes';
const segments = routes + '/' + route + '/segments';
const files = routes + '/' + route + '/download';
const recent = 'logs/recent';
const start = 1700000000;
const first = route + '--0';
const tail = route + '--103';
const firstSources = 'logs/segments/' + first + '/sources';
const tailSources = 'logs/segments/' + tail + '/sources';
const sourceFeatures = ['read_dashcam_sources', 'read_dashcam_file', 'preview_dashcam_download', 'download_dashcam'];
const frontSize = 32 * 1024 * 1024;

function recording(root, name, end, file = 'rlog.zst', data = 'fixture') {
  const dir = join(root, 'realdata', name);
  mkdirSync(dir, { recursive: true });
  const path = join(dir, file);
  writeFileSync(path, data);
  utimesSync(path, end, end);
}

function download(url, path, options = {}) {
  return fetch(url + '/api/v1/' + path, { signal: AbortSignal.timeout(15000), redirect: 'error', ...options });
}

async function attachment(url, path) {
  const head = await download(url, path, { method: 'HEAD' });
  assert.equal(head.status, 200);
  assert.equal(head.body, null);
  const response = await download(url, path);
  assert.equal(response.status, 200);
  const bytes = Buffer.from(await response.arrayBuffer());
  const { headers } = response;
  assert.equal(headers.get('content-length'), String(bytes.length));
  for (const name of ['content-disposition', 'content-length', 'content-type'])
    assert.equal(head.headers.get(name), headers.get(name));
  return { bytes, headers };
}

async function verifyDownloads(root, api, url) {
  const third = route + '--2';
  const camera = Buffer.alloc(513, 0xa5); // Cross a tar block boundary.
  recording(root, third, start + 180, 'fcamera.ts', camera);
  recording(root, third, start + 180, 'qlog.bz2');
  const before = readdirSync(root, { recursive: true }).sort();
  const { revision } = await api(segments + '?limit=1');
  const preview = files + '/preview?';
  const selection = new URLSearchParams({ revision, all: false, ids: '0,2' });
  const { selected, stamp, options } = await api(preview + selection);
  assert.equal(selected, 2);
  assert.ok(typeof stamp === 'string' && stamp.length > 0);
  assert.deepEqual(options.sort((a, b) => a.kind.localeCompare(b.kind)), [
    { kind: 'driver', files: 0, bytes: 0, missing: [0, 2] },
    { kind: 'front', files: 1, bytes: camera.length, missing: [0] },
    { kind: 'qlog', files: 1, bytes: 7, missing: [0] },
    { kind: 'rlog', files: 2, bytes: 14, missing: [] },
    { kind: 'video', files: 0, bytes: 0, missing: [0, 2] },
    { kind: 'wide', files: 0, bytes: 0, missing: [0, 2] },
  ]);
  // Select across page boundaries, excluding the only completed front camera.
  const rest = await api(preview + 'revision=' + revision + '&all=true&ids=2');
  assert.equal(rest.selected, 102);
  assert.equal(rest.options.find(option => option.kind === 'front').files, 0);

  const path = kinds => files + '?' + selection + '&' + new URLSearchParams({ stamp, kinds });
  const single = await attachment(url, path('front'));
  assert.equal(single.headers.get('content-disposition'), 'attachment; filename="' + third + '--fcamera.ts"');
  assert.deepEqual(single.bytes, camera);
  const { bytes: archive, headers } = await attachment(url, path('front,rlog'));
  assert.match(headers.get('content-disposition'), /^attachment; filename="[^/"]+\.tar"$/);
  assert.equal(headers.get('content-type'), 'application/x-tar');
  assert.equal(archive.toString('ascii', 257, 262), 'ustar');
  const members = execFileSync('tar', ['-tf', '-'], { input: archive, encoding: 'utf8' }).trim().split('\n');
  assert.deepEqual(members.sort(), [first + '/rlog.zst', third + '/fcamera.ts', third + '/rlog.zst']);
  for (const name of members) {
    const bytes = execFileSync('tar', ['-xOf', '-', name], { input: archive });
    assert.deepEqual(bytes, readFileSync(join(root, 'realdata', name)));
  }
  assert.deepEqual(readdirSync(root, { recursive: true }).sort(), before);

  for (const ids of ['2,2', '02', '103'])
    await api(preview + 'revision=' + revision + '&all=false&ids=' + ids, 'GET', undefined, 400);
  for (const invalid of [preview + selection + '&ids=1', path('rlog,rlog'), path('fcamera.ts'), path('rlog') + '&kinds=front']) {
    await api(invalid, 'GET', undefined, 400);
  }
  await api(path('wide'), 'GET', undefined, 404);
  // Names and segment revision stay the same while a selected file changes.
  recording(root, third, start + 180, 'fcamera.ts', 'changed');
  await api(path('front,rlog'), 'GET', undefined, 409);
}

async function verifyTailSources(api, url) {
  assert.deepEqual(await api(tailSources), { segment: tail, index: 103, files: [
    { kind: 'video', name: 'qcamera.ts', size: 10, format: 'mpegts' },
    { kind: 'rlog', name: 'rlog.zst', size: 7, format: 'zstd' },
    { kind: 'qlog', name: 'qlog.bz2', size: 7, format: 'bzip2' },
    { kind: 'front', name: 'fcamera.hevc', size: frontSize, format: 'hevc' },
    { kind: 'wide', name: 'ecamera.ts', size: 7, format: 'mpegts' },
    { kind: 'driver', name: 'dcamera.hevc', size: 7, format: 'hevc' },
  ] });

  // Cancel a sparse file transfer after the first chunk, then read the same source again.
  const front = tailSources + '/front';
  const transfer = await download(url, front);
  assert.equal(transfer.status, 200);
  assert.equal(transfer.headers.get('content-length'), String(frontSize));
  const reader = transfer.body.getReader();
  const { value } = await reader.read();
  assert.ok(value.length > 0 && value.length < frontSize);
  await reader.cancel();
  const retry = await download(url, front, { headers: { Range: 'bytes=0-6' } });
  assert.equal(retry.status, 206);
  assert.equal(await retry.text(), 'fixture');

  const video = tailSources + '/video';
  const head = await download(url, video, { method: 'HEAD' });
  assert.equal(head.status, 200);
  assert.equal(head.headers.get('accept-ranges'), 'bytes');
  assert.equal(head.headers.get('content-length'), '10');
  assert.equal(head.body, null);
  for (const [range, status, contentRange, data] of [
    ['bytes=2-5', 206, 'bytes 2-5/10', 'il-v'],
    ['bytes=-3', 206, 'bytes 7-9/10', 'deo'],
    ['bytes=10-', 416, 'bytes */10', ''],
  ]) {
    const response = await download(url, video, { headers: { Range: range } });
    assert.equal(response.status, status, range);
    assert.equal(response.headers.get('content-range'), contentRange);
    assert.equal(response.headers.get('content-length'), String(data.length));
    assert.equal(await response.text(), data);
  }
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
  // The logger's container, with the audio track a browser conversion used to drop.
  const ts = join(root, 'realdata', route + '--3', 'qcamera.ts');
  execFileSync(ffmpeg, ['-v', 'error', '-nostdin', '-f', 'lavfi', '-i', 'color=red:s=320x180:r=10:d=4',
    '-f', 'lavfi', '-i', 'sine=d=4', '-c:v', 'mpeg4', '-c:a', 'aac', '-threads', '1', ts], { timeout: 10000 });
  utimesSync(ts, start + 240, start + 240);
  writeFileSync(join(root, 'ffmpeg'), ffmpeg);
  return true;
}

async function verifyImages(root, api, url) {
  const clip = readFileSync(join(root, 'realdata', first, 'qcamera.mp4'));
  const video = await download(url, firstSources + '/video');
  assert.equal(video.status, 200);
  assert.equal(video.headers.get('content-type'), 'video/mp4');
  assert.deepEqual(Buffer.from(await video.arrayBuffer()), clip);
  for (const [kind, mime] of [['thumbnail', 'image/jpeg'], ['preview', 'video/mp4']]) {
    const path = 'logs/' + kind + '/';
    const response = await download(url, path + first);
    assert.equal(response.status, 200);
    assert.equal(response.headers.get('content-type'), mime);
    const bytes = Buffer.from(await response.arrayBuffer());
    assert.ok(bytes.length > 100);
    if (kind === 'thumbnail') {
      assert.equal(bytes.toString('hex', 0, 3), 'ffd8ff');
      assert.equal(bytes.toString('hex', bytes.length - 2), 'ffd9');
    } else {
      // Short, silent, and with its metadata first.
      const boxes = bytes.toString('latin1');
      assert.equal(boxes.slice(4, 8), 'ftyp');
      assert.ok(boxes.indexOf('moov') > 0 && boxes.indexOf('moov') < boxes.indexOf('mdat'));
      assert.ok(boxes.includes('vide') && !boxes.includes('soun'));
      const range = await download(url, path + first, { headers: { Range: 'bytes=4-7' } });
      assert.equal(range.status, 206);
      assert.equal(await range.text(), 'ftyp');
    }
    await api(path + route + '--1', 'GET', undefined, 404);
  }
  await api('logs/thumbnail/' + tail, 'GET', undefined, 503); // Corrupt TS

  const playable = segment => 'logs/segments/' + segment + '/video';
  const same = await download(url, playable(first));
  assert.deepEqual(Buffer.from(await same.arrayBuffer()), clip);
  const before = readdirSync(root, { recursive: true }).sort();
  // Parallel reads share one conversion, each with an independent position.
  const [full, part] = await Promise.all([
    download(url, playable(route + '--3')), download(url, playable(route + '--3'), { headers: { Range: 'bytes=4-7' } }),
  ]);
  assert.equal(full.status, 200);
  assert.equal(full.headers.get('content-type'), 'video/mp4');
  const mp4 = Buffer.from(await full.arrayBuffer());
  assert.equal(part.status, 206);
  assert.equal(await part.text(), 'ftyp');
  const boxes = mp4.toString('latin1');
  assert.ok(boxes.indexOf('moov') > 0 && boxes.indexOf('moov') < boxes.indexOf('mdat'), 'metadata precedes media');
  assert.ok(boxes.includes('vide') && boxes.includes('soun'), 'audio track');
  assert.deepEqual(readdirSync(root, { recursive: true }).sort(), before, 'conversion leaves no files');
  await api(playable(tail), 'GET', undefined, 503);
  await api(playable(route + '--1'), 'GET', undefined, 404);
}

export async function verifyDashcam(root, host) {
  const state = join(root, 'data/state/dashcam_read_state.json');
  const saved = JSON.stringify({ version: 1, recentSegment: first, updatedAt: start });
  writeFileSync(state, saved);
  // Older routes have newer file timestamps, so only creation order is correct.
  for (const name of older) recording(root, name + '--0', start + 10000);
  for (let i = 0; i <= 103; i++) recording(root, route + '--' + i, start + 60 * (i + 1));
  recording(root, tail, start + 6240, 'qcamera.ts', 'tail-video');
  for (const name of ['qlog.bz2', 'fcamera.hevc', 'ecamera.ts', 'dcamera.hevc'])
    recording(root, tail, start + 6240, name);
  truncateSync(join(root, 'realdata', tail, 'fcamera.hevc'), frontSize);
  const lock = join(root, 'realdata', tail, 'rlog.lock');
  writeFileSync(lock, '');
  // loggerd keeps the log open for as long as the segment is being recorded.
  const logger = openSync(join(root, 'realdata', tail, 'rlog.zst'), 'a');
  await host('read', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['read_dashcam_routes', 'read_dashcam_segments', 'read_dashcam_recent', ...sourceFeatures])
      assert.ok(features.includes(name), name);
    for (const name of ['mark_dashcam_recent', 'dashcam_thumbnail', 'dashcam_preview', 'dashcam_video'])
      assert.ok(!features.includes(name), name);
    assert.deepEqual(await api(recent), { segment: first });
    await api(recent, 'PATCH', { segment: route + '--1' }, 503);
    await api('logs/thumbnail/' + first, 'GET', undefined, 503);
    assert.deepEqual(await api(firstSources), { segment: first, index: 0, files: [
      { kind: 'rlog', name: 'rlog.zst', size: 7, format: 'zstd' },
    ] });
    const log = await download(url, firstSources + '/rlog');
    assert.equal(log.status, 200);
    assert.equal(await log.text(), 'fixture');
    await api(firstSources + '/rlog.zst', 'GET', undefined, 400);
    await api(firstSources + '/video', 'GET', undefined, 404);
    await verifyDownloads(root, api, url);
  });
  assert.equal(readFileSync(state, 'utf8'), saved);
  const media = prepareMedia(root);
  await host('full', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    for (const name of ['mark_dashcam_recent', ...sourceFeatures]) assert.ok(features.includes(name), name);
    for (const name of ['dashcam_thumbnail', 'dashcam_preview', 'dashcam_video']) assert.equal(features.includes(name), media);
    const page = await api(routes + '?offset=0&limit=2');
    const more = await api(routes + '?offset=2&limit=2');
    const oldest = await api(routes + '?offset=0&limit=100&order=asc');
    assert.deepEqual(oldest.items, page.items.concat(more.items).toReversed());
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
    await api(tailSources, 'GET', undefined, 404);
    await api(tailSources + '/video', 'GET', undefined, 404);
    if (media) await api('logs/thumbnail/' + tail, 'GET', undefined, 404);
    assert.equal(readFileSync(state, 'utf8'), saved);

    // Removing only the nested lock leaves the realdata root mtime unchanged.
    unlinkSync(lock);
    closeSync(logger);
    // A lock without a writer is what a power cut leaves behind.
    writeFileSync(lock, '');
    const refreshed = await api(segments + '?offset=0&limit=1&order=desc');
    assert.equal(refreshed.total, 104);
    assert.notEqual(refreshed.revision, asc.revision);
    assert.deepEqual(refreshed.items, [{ segment: tail, index: 103, start: start + 6180, end: start + 6240, video: true }]);
    await verifyTailSources(api, url);
    assert.deepEqual(await api(recent, 'PATCH', { segment: tail }), { segment: tail });
    if (media) await verifyImages(root, api, url);
  });
  const persisted = JSON.parse(readFileSync(state, 'utf8'));
  assert.equal(persisted.version, 1);
  assert.equal(persisted.recentSegment, tail);
  assert.ok(Number.isInteger(persisted.updatedAt) && persisted.updatedAt > start);
  await host('read', async api => assert.deepEqual(await api(recent), { segment: tail }));
}
