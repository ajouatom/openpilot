// Use the device paths inside boot.sh's disposable root, without a transcoder.
import assert from 'node:assert/strict';
import { closeSync, existsSync, mkdirSync, openSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { checkTransfer, features as uploadFeatures, finished, key, listen, target, upload } from './upload.mjs';

const features = [
  'read_dashcam_routes', 'read_dashcam_segments', 'read_dashcam_sources', 'read_dashcam_file',
  'read_dashcam_recent', 'mark_dashcam_recent', 'preview_dashcam_download', 'download_dashcam',
  'read_screen_recordings', 'read_screen_recording_info', 'play_screen_recording', 'download_screen_recording',
  'delete_screen_recording', ...uploadFeatures,
];

export function mediaFixture(work) {
  const root = join(work, 'data/media/0');
  const route = '00000010--0000000001';
  const segment = route + '--0';
  const last = route + '--2';
  const videos = join(root, 'screenrecord');
  const name = '20231114-221320.mp4';
  const pending = join(videos, '20231114-221420.mp4');
  const clip = readFileSync(new URL('../web/apps/web/src/entities/logs/media/graphs.mp4', import.meta.url));
  const files = [
    [segment, { 'rlog.zst': 'fixture', 'qcamera.mp4': clip, 'dcamera.hevc': 'private' }],
    [route + '--1', { 'rlog.zst': 'skip' }],
    [last, { 'rlog.bz2': 'last', 'qcamera.ts': 'original', 'qlog.zst': 'quick' }],
  ];
  for (const [id, entries] of files) {
    const dir = join(root, 'realdata', id);
    mkdirSync(dir, { recursive: true });
    for (const [filename, data] of Object.entries(entries)) writeFileSync(join(dir, filename), data);
  }
  const serial = 'TESTDEVICE01';
  writeFileSync(join(work, 'data/params/d/DongleId'), 'UnregisteredDevice');
  writeFileSync(join(work, 'data/params/d/HardwareSerial'), serial);
  mkdirSync(videos, { recursive: true });
  writeFileSync(join(videos, name), clip);

  async function checkUpload(api, revision) {
    const initial = await api(target);
    assert.equal(initial.stored, false);
    const receiver = { calls: [], notifications: [], complete: true };
    const server = await listen(receiver);
    let saved;
    try {
      saved = await api(target, 'PATCH', { address: receiver.origin, revision: initial.revision });
      const selection = { route, revision, all: false, ids: ['0', '2'], include_all: false };
      const plan = await api(upload + '/preview', 'POST', selection);
      assert.equal(plan.target, receiver.origin);
      assert.deepEqual(plan.segments, [
        { segment, files: 2, bytes: clip.length + 7, names: ['qcamera.mp4', 'rlog.zst'] },
        { segment: last, files: 2, bytes: 12, names: ['qcamera.ts', 'rlog.bz2'] },
      ]);
      assert.deepEqual(plan.file_counts, { qcamera: 2, rlog: 2, other: 0 });
      const job = await api(upload, 'POST', { selection, stamp: plan.stamp, key: key() }, 202);
      assert.equal(job.kind, 'log_upload');
      const sent = await finished(api, job);
      assert.equal(sent.job.status, 'succeeded');
      assert.equal(sent.job.succeeded, 2);
      assert.equal(sent.completed, true);
      assert.equal(sent.bytes, plan.segments[0].bytes + plan.segments[1].bytes);
      assert.equal(sent.total_bytes, sent.bytes);
      assert.equal((await api('jobs/' + job.job_id)).status, 'succeeded');
      const receipt = checkTransfer(root, receiver, [
        segment + '/qcamera.mp4', segment + '/rlog.zst', last + '/qcamera.ts', last + '/rlog.bz2',
      ], serial);
      assert.equal(receipt.uploaded, 2);
      assert.equal(receipt.deviceId, serial);
      assert.equal(receipt.meta.deviceId, serial);
      assert.equal(receipt.meta.serial, serial);
      assert.equal(receipt.meta.dongleId, '');
      assert.deepEqual(receiver.notifications, []);
      for (const [id, entries] of files) {
        for (const [filename, data] of Object.entries(entries)) {
          assert.deepEqual(readFileSync(join(root, 'realdata', id, filename)), Buffer.from(data));
        }
      }
    } finally {
      server.close();
      server.closeAllConnections();
      if (saved) assert.deepEqual(await api(target, 'PATCH', { address: '', revision: saved.revision }), initial);
    }
  }

  async function check(base, api, provided) {
    for (const feature of features) assert.ok(provided.has(feature), feature);
    const routes = 'logs/routes';
    const sources = 'logs/segments/' + segment + '/sources';
    const download = routes + '/' + route + '/download';
    assert.equal((await api(routes)).items[0].route, route);
    const { items, revision } = await api(routes + '/' + route + '/segments');
    assert.deepEqual(items.map(item => item.segment), files.map(([id]) => id));
    assert.ok((await api(sources)).files.some(file => file.kind === 'video' && file.name === 'qcamera.mp4'));
    assert.deepEqual(await api('logs/recent', 'PATCH', { segment }), { segment });
    const selection = new URLSearchParams({ revision, all: false, ids: '0' });
    const preview = await api(download + '/preview?' + selection);
    assert.equal(preview.selected, 1);
    selection.set('stamp', preview.stamp);
    selection.set('kinds', 'video');

    const [item] = (await api('logs/recordings')).items;
    assert.equal(item.name, name);
    assert.equal(item.active, false);
    const recording = 'logs/recordings/' + item.id;
    assert.deepEqual((await api(recording + '/info')).recording, item);
    const get = (path, headers) => fetch(base + '/api/v1/' + path, {
      headers, signal: AbortSignal.timeout(5000), redirect: 'error',
    });
    for (const path of [sources + '/video', recording + '/video']) {
      const response = await get(path, { Range: 'bytes=4-31' });
      assert.equal(response.status, 206, path);
      assert.equal(response.headers.get('content-range'), 'bytes 4-31/' + clip.length);
      assert.deepEqual(Buffer.from(await response.arrayBuffer()), clip.subarray(4, 32));
    }
    for (const [path, filename] of [[download + '?' + selection, segment + '--qcamera.mp4'], [recording + '/download', name]]) {
      const response = await get(path);
      assert.equal(response.status, 200, path);
      assert.equal(response.headers.get('content-disposition'), 'attachment; filename="' + filename + '"');
      assert.deepEqual(Buffer.from(await response.arrayBuffer()), clip);
    }
    // A live writer must protect even an otherwise complete MP4.
    const writer = openSync(pending, 'w');
    try {
      writeFileSync(writer, clip);
      const active = (await api('logs/recordings')).items.find(entry => entry.active);
      assert.ok(active && active.id !== item.id);
      await api('logs/recordings/' + active.id, 'DELETE', undefined, 409);
      await api(recording, 'DELETE', undefined, 204);
    } finally {
      closeSync(writer);
    }
    assert.equal(existsSync(join(videos, name)), false);
    assert.deepEqual(readFileSync(pending), clip);
    await checkUpload(api, revision);
  }

  let remaining;
  async function checkRestart(api) {
    assert.deepEqual(await api('logs/recent'), { segment });
    const reset = await api(target);
    assert.equal(reset.stored, false);
    assert.equal(reset.origin, reset.default_origin);
    // With the writer closed, the surviving clip would now be deletable.
    const { items } = await api('logs/recordings');
    assert.equal(items.length, 1);
    assert.equal(items[0].active, false);
    remaining = 'logs/recordings/' + items[0].id;
  }

  async function checkRecovery(api) {
    const { supported_features } = await api('capabilities');
    for (const feature of features) assert.ok(!supported_features.includes(feature), feature);
    for (const path of ['logs/routes', 'logs/recordings', target]) await api(path, 'GET', undefined, 503);
    await api(upload + '/preview', 'POST', { recent: 2, include_all: false }, 503);
    await api(upload, 'POST', {}, 503);
    await api(remaining, 'DELETE', undefined, 503);
    assert.deepEqual(readFileSync(pending), clip);
  }

  return { check, checkRestart, checkRecovery };
}
