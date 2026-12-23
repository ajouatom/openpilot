// Use the device paths inside boot.sh's disposable root, without a transcoder.
import assert from 'node:assert/strict';
import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const features = [
  'read_dashcam_routes', 'read_dashcam_segments', 'read_dashcam_sources', 'read_dashcam_file',
  'read_dashcam_recent', 'mark_dashcam_recent', 'preview_dashcam_download', 'download_dashcam',
  'read_screen_recordings', 'read_screen_recording_info', 'play_screen_recording', 'download_screen_recording',
];

export function mediaFixture(work) {
  const root = join(work, 'data/media/0');
  const route = '00000010--0000000001';
  const segment = route + '--0';
  const dir = join(root, 'realdata', segment);
  const videos = join(root, 'screenrecord');
  const name = '20231114-221320.mp4';
  const clip = readFileSync(new URL('../web/apps/web/src/entities/logs/media/graphs.mp4', import.meta.url));
  mkdirSync(dir, { recursive: true });
  mkdirSync(videos, { recursive: true });
  writeFileSync(join(dir, 'rlog.zst'), 'fixture');
  writeFileSync(join(dir, 'qcamera.mp4'), clip);
  writeFileSync(join(videos, name), clip);

  async function check(base, api, provided) {
    for (const feature of features) assert.ok(provided.has(feature), feature);
    assert.ok(!provided.has('delete_screen_recording'));
    const routes = 'logs/routes';
    const sources = 'logs/segments/' + segment + '/sources';
    const download = routes + '/' + route + '/download';
    assert.equal((await api(routes)).items[0].route, route);
    const { items, revision } = await api(routes + '/' + route + '/segments');
    assert.equal(items[0].segment, segment);
    assert.ok((await api(sources)).files.some(file => file.kind === 'video' && file.name === 'qcamera.mp4'));
    assert.deepEqual(await api('logs/recent', 'PATCH', { segment }), { segment });
    const selection = new URLSearchParams({ revision, all: false, ids: '0' });
    const preview = await api(download + '/preview?' + selection);
    assert.equal(preview.selected, 1);
    selection.set('stamp', preview.stamp);
    selection.set('kinds', 'video');

    const [item] = (await api('logs/recordings')).items;
    assert.equal(item.name, name);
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
    await api(recording, 'DELETE', undefined, 503);
    assert.deepEqual(readFileSync(join(videos, name)), clip);
  }

  async function checkRecovery(api) {
    const { supported_features } = await api('capabilities');
    for (const feature of [...features, 'delete_screen_recording']) assert.ok(!supported_features.includes(feature), feature);
    for (const path of ['logs/routes', 'logs/recordings']) await api(path, 'GET', undefined, 503);
  }

  return { segment, check, checkRecovery };
}
