import assert from 'node:assert/strict';
import { execFileSync, spawnSync } from 'node:child_process';
import { closeSync, existsSync, mkdirSync, openSync, readFileSync, renameSync, statSync, symlinkSync, utimesSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const recordings = 'logs/recordings';
const path = item => recordings + '/' + item.id;
const name = '20231114-221320.mp4';
const modified = 1700000004;
const readFeatures = ['read_screen_recordings', 'read_screen_recording_info', 'play_screen_recording', 'download_screen_recording'];

function prepare(root) {
  const videos = join(root, 'videos');
  const movies = join(root, 'Movies');
  mkdirSync(videos);
  mkdirSync(movies);
  const file = join(videos, name);
  const other = join(movies, name);
  const probe = spawnSync('sh', ['-c', 'command -v ffmpeg'], { encoding: 'utf8' });
  const media = probe.status === 0;
  if (media) {
    const ffmpeg = probe.stdout.trim();
    execFileSync(ffmpeg, ['-v', 'error', '-nostdin', '-f', 'lavfi', '-i', 'color=blue:s=320x180:r=10:d=4',
      '-c:v', 'libx264', '-threads', '1', file], { timeout: 10000 });
    writeFileSync(join(root, 'ffmpeg'), ffmpeg);
  } else {
    assert.ok(!process.env.GITHUB_ACTIONS, 'FFmpeg is required for the recording integration test on CI');
    writeFileSync(file, readFileSync(new URL('../web/apps/web/src/entities/logs/media/graphs.mp4', import.meta.url)));
  }
  const clip = readFileSync(file);
  writeFileSync(other, clip);
  utimesSync(file, modified, modified);
  utimesSync(other, modified - 60, modified - 60);
  symlinkSync(other, join(videos, 'link.mp4'));
  writeFileSync(join(videos, 'ignore.txt'), 'not a recording');
  return { file, other, clip, media };
}

function fetchFile(url, item, resource, options) {
  return fetch(url + '/api/v1/' + path(item) + '/' + resource, {
    redirect: 'error', signal: AbortSignal.timeout(15000), ...options,
  });
}

async function verifyMedia(api, url, item, { clip, media }) {
  const info = await api(path(item) + '/info');
  assert.deepEqual(info.recording, item);
  if (media) {
    assert.equal(item.duration_ms, 4000);
    assert.equal(info.width, 320);
    assert.equal(info.height, 180);
    assert.equal(info.fps, 10);
    assert.equal(info.codec, 'H.264');
    const thumbnail = await fetchFile(url, item, 'thumbnail');
    assert.equal(thumbnail.status, 200);
    assert.equal(thumbnail.headers.get('content-type'), 'image/jpeg');
    const image = Buffer.from(await thumbnail.arrayBuffer());
    assert.equal(image.toString('hex', 0, 3), 'ffd8ff');
    assert.equal(image.subarray(-2).toString('hex'), 'ffd9');
  } else {
    await api(path(item) + '/thumbnail', 'GET', undefined, 503);
  }

  const head = await fetchFile(url, item, 'video', { method: 'HEAD' });
  assert.equal(head.status, 200);
  assert.equal(head.headers.get('content-type'), 'video/mp4');
  assert.equal(head.headers.get('content-length'), String(clip.length));
  assert.equal(head.headers.get('accept-ranges'), 'bytes');
  assert.equal(head.body, null);
  const range = await fetchFile(url, item, 'video', { headers: { Range: 'bytes=4-31' } });
  assert.equal(range.status, 206);
  assert.equal(range.headers.get('content-range'), 'bytes 4-31/' + clip.length);
  assert.deepEqual(Buffer.from(await range.arrayBuffer()), clip.subarray(4, 32));
  const download = await fetchFile(url, item, 'download');
  assert.equal(download.status, 200);
  assert.equal(download.headers.get('content-disposition'), 'attachment; filename="' + name + '"');
  assert.deepEqual(Buffer.from(await download.arrayBuffer()), clip);
}

export async function verifyRecordings(root, host) {
  const fixture = prepare(root);
  const { file, other, clip, media } = fixture;
  await host('read', async (api, url) => {
    const features = (await api('capabilities')).supported_features;
    for (const feature of readFeatures) assert.ok(features.includes(feature), feature);
    assert.equal(features.includes('screen_recording_thumbnail'), media);
    assert.ok(!features.includes('delete_screen_recording'));
    const first = await api(recordings + '?offset=0&limit=1');
    const second = await api(recordings + '?offset=1&limit=1');
    assert.equal(first.total, 2);
    assert.equal(first.items.length, 1);
    assert.equal(second.items.length, 1);
    assert.ok(typeof first.revision === 'string' && first.revision && first.revision === second.revision);
    const [item] = first.items;
    const [older] = second.items;
    assert.notEqual(item.id, older.id);
    for (const recording of [item, older]) {
      assert.match(recording.id, /^[0-9a-f]{32}$/);
      assert.equal(recording.name, name);
      assert.equal(recording.ext, 'mp4');
      assert.equal(recording.size, clip.length);
      assert.equal(recording.active, false);
      assert.equal(recording.elapsed_ms, undefined);
    }
    assert.equal(item.modified, modified);
    assert.equal(older.modified, modified - 60);
    await verifyMedia(api, url, item, fixture);
    await api(path(item), 'DELETE', undefined, 503);
    assert.deepEqual(readFileSync(file), clip);
  });

  // The recorder has written the MP4 header but has not finalized the movie.
  const pending = join(root, 'videos/20231114-221420.mp4');
  const partial = clip.subarray(0, 64);
  await host('full', async api => {
    assert.ok((await api('capabilities')).supported_features.includes('delete_screen_recording'));
    const writer = openSync(pending, 'w');
    try {
      writeFileSync(writer, partial);
      const { birthtimeMs } = statSync(pending);
      const live = await api(recordings + '?offset=0&limit=1');
      const [current] = live.items;
      assert.equal(current.active, true);
      assert.ok(Number.isSafeInteger(current.elapsed_ms) && current.elapsed_ms >= 0);
      assert.ok(Math.abs(Date.now() - birthtimeMs - current.elapsed_ms) < 2000);
      const stale = new Date(Date.now() - 30000);
      utimesSync(pending, stale, stale);
      const delayed = await api(recordings + '?offset=0&limit=1');
      assert.equal(delayed.items[0].elapsed_ms, undefined);
      utimesSync(pending, new Date(), new Date());
      const [recording] = (await api(recordings + '?offset=0&limit=1')).items;
      assert.equal(recording.active, true);
      await api(path(recording) + '/video', 'GET', undefined, 409);
      await api(path(recording), 'DELETE', undefined, 409);
    } finally {
      closeSync(writer);
    }
    const before = await api(recordings + '?offset=0&limit=3');
    assert.equal(before.total, 3);
    const [interrupted, item, older] = before.items;
    assert.equal(interrupted.active, false, 'nobody writes to a file left by a power cut');
    assert.equal(interrupted.elapsed_ms, undefined);
    assert.equal(interrupted.duration_ms, undefined);
    assert.deepEqual(readFileSync(pending), partial);

    // Replace the file while keeping its name, contents, length and modified time.
    const replacement = join(root, 'next.mp4');
    writeFileSync(replacement, clip);
    utimesSync(replacement, modified, modified);
    renameSync(replacement, file);
    await api(path(item), 'DELETE', undefined, 404);
    assert.deepEqual(readFileSync(file), clip);
    const refreshed = await api(recordings + '?offset=0&limit=3');
    assert.notEqual(refreshed.revision, before.revision);
    const current = refreshed.items[1];
    assert.notEqual(current.id, item.id);
    await api(path(current), 'DELETE', undefined, 204);
    await api(path(current), 'DELETE', undefined, 404);
    assert.equal(existsSync(file), false);
    assert.deepEqual(readFileSync(other), clip);
    const after = await api(recordings + '?offset=0&limit=3');
    assert.equal(after.total, 2);
    assert.deepEqual(after.items, [interrupted, older]);
    await api(path(interrupted), 'DELETE', undefined, 204);
    assert.equal(existsSync(pending), false);
  });
}
