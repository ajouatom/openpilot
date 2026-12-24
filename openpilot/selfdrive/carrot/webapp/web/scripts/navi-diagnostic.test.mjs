import assert from 'node:assert/strict';
import test from 'node:test';
import { setImmediate as settle } from 'node:timers/promises';
import { reportPlayback } from '../apps/web/src/device/drive/navi/diagnostic.ts';

test('playback samples stay local, bounded and free of route, device and error text', async t => {
  globalThis.location = new URL('http://localhost:7000/drive');
  globalThis.document = { hidden: false };
  t.after(() => { delete globalThis.location; delete globalThis.document; });
  t.mock.timers.enable({ apis: ['setTimeout', 'setInterval'] });
  const fetch = t.mock.method(globalThis, 'fetch', (_, { signal }) => new Promise((_, reject) => {
    signal.addEventListener('abort', () => reject(signal.reason), { once: true });
  }));
  const video = {
    src: 'blob:private-url', currentTime: 1.23456, videoWidth: 160, videoHeight: 96,
    readyState: 4, networkState: 2, paused: false, error: { code: 3, message: 'private-message' },
    getVideoPlaybackQuality: () => ({ totalVideoFrames: 10, droppedVideoFrames: 2, private: 'identity' }),
  };
  const stop = reportPlayback(video, () => ({
    map: true, playing: true, retries: 1, socket: 1, sessionId: 'private', route: 'private',
  }));
  t.mock.timers.tick(2000);
  const [url, request] = fetch.mock.calls[0].arguments;
  assert.equal(url.href, 'http://localhost:7000/api/v1/navi/client-diagnostic');
  assert.equal(request.method, 'POST');
  assert.equal(request.credentials, 'omit');
  assert.equal(request.redirect, 'error');
  assert.ok(Buffer.byteLength(request.body) < 8192);
  assert.deepEqual(JSON.parse(request.body), {
    decoderMode: 'mse', mediaPipeline: 'server-fmp4', presentationMode: 'video', mediaSocketState: 1, mediaRetries: 1,
    mse: {
      hasFrame: true, videoVisible: true, paused: false, currentTime: 1.235,
      videoWidth: 160, videoHeight: 96, readyStateCode: 4, networkStateCode: 2,
      errorCode: 3, totalVideoFrames: 10, droppedVideoFrames: 2,
    },
  });
  t.mock.timers.tick(1500);
  assert.ok(request.signal.aborted);
  await settle();
  document.hidden = true;
  t.mock.timers.tick(2000);
  assert.equal(fetch.mock.callCount(), 1);
  document.hidden = false;
  t.mock.timers.tick(500);
  assert.equal(fetch.mock.callCount(), 2);
  stop();
  assert.ok(fetch.mock.calls[1].arguments[1].signal.aborted);
  await settle();
  t.mock.timers.tick(8000);
  assert.equal(fetch.mock.callCount(), 2);
});
