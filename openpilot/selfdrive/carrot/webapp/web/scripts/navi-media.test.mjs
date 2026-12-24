import assert from 'node:assert/strict';
import { resolveObjectURL } from 'node:buffer';
import test from 'node:test';
import { createNaviMedia, supportsMap } from '../apps/web/src/device/drive/navi/media.ts';
import { decodeMedia } from '../apps/web/src/device/drive/navi/wire.ts';

const png = Buffer.from('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=', 'base64');
const image = { type: 'carrotNaviMedia', kind: 'image', name: 'lane_bottom', messageType: 1, formatOrReason: 1 };
const map = { type: 'carrotNaviFmp4', kind: 'fmp4', name: 'map_main' };
const clear = { messageType: 4, present: false };

function wire(fields, payload = []) {
  const header = Buffer.from(JSON.stringify({ version: 1, sessionId: 'A', sequence: 0, present: true, ...fields }));
  const bytes = new Uint8Array(9 + header.length + payload.length);
  bytes.set(Buffer.from('CNWB\x01'));
  new DataView(bytes.buffer).setUint32(5, header.length);
  bytes.set(header, 9);
  bytes.set(payload, 9 + header.length);
  return bytes.buffer;
}

test('D03 rejects malformed CNWB, unexpected streams, spoofed PNGs and oversized decoded images', () => {
  const good = wire(image, png);
  const huge = Buffer.from(png);
  huge.writeUInt32BE(4_194_305, 16);
  const invalidJson = good.slice(0);
  new Uint8Array(invalidJson)[9] = 0xff;
  for (const invalid of [
    good.slice(0, 8), good.slice(1), good.slice(0, 13), invalidJson,
    wire({ ...image, name: '__proto__' }, png), wire({ ...image, sequence: -1 }, png),
    wire({ ...image, reason: 'x'.repeat(16_384) }, png), wire(image, Buffer.from('<svg/>')), wire(image, huge),
    wire({ ...map, messageType: 2, mime: 'text/html' }, png), wire({ ...map, messageType: 3, flags: 1 }, png),
  ]) assert.equal(decodeMedia(invalid), undefined);
});

test('D03 overlays work without MSE, clear monotonically and release URLs on replacement and reset', () => {
  assert.equal(supportsMap(), false);
  const changes = [];
  const media = createNaviMedia(null, { overlay: (name, url) => changes.push([name, url]) });
  media.receive(wire(image, png));
  const [[name, url]] = changes;
  assert.equal(name, 'lane_bottom');
  assert.equal(resolveObjectURL(url).type, 'image/png');
  media.receive(wire({ ...image, sequence: 1 }, png));
  assert.equal(resolveObjectURL(url), undefined);
  media.receive(wire({ ...image, sequence: 2, ...clear }));
  media.receive(wire({ ...image, sequence: 1 }, png));
  assert.deepEqual(changes.slice(2), [[name, undefined]]);
  media.receive(wire({ ...image, sessionId: 'B' }, png));
  const next = changes[3][1];
  media.reset();
  media.reset();
  assert.equal(resolveObjectURL(next), undefined);
  assert.deepEqual(changes.slice(4), [[name, undefined]]);
});

test('D03 keeps the last overlays over a dropped socket until they are sent again or expire', t => {
  t.mock.timers.enable({ apis: ['setTimeout'] });
  const shown = {};
  const media = createNaviMedia(null, { overlay: (name, url) => { shown[name] = url; } });
  const lane = sequence => wire({ ...image, sequence }, png);
  const arrow = sequence => wire({ ...image, name: 'tbt_current_compact', sequence }, png);
  media.receive(lane(5));
  media.receive(arrow(9));
  const before = { ...shown };
  media.hold();
  t.mock.timers.tick(2000);
  assert.deepEqual(shown, before);
  // The new subscription sends the unchanged arrow again. A second drop adds no time.
  media.receive(arrow(9));
  assert.equal(resolveObjectURL(before.tbt_current_compact), undefined);
  assert.ok(resolveObjectURL(shown.tbt_current_compact));
  media.hold();
  media.receive(arrow(9));
  t.mock.timers.tick(1000);
  assert.equal(shown.lane_bottom, undefined);
  assert.equal(resolveObjectURL(before.lane_bottom), undefined);
  assert.ok(resolveObjectURL(shown.tbt_current_compact));
  // Confirmed images are ordinary again: no expiry, and old packets stay out.
  t.mock.timers.tick(10_000);
  const current = shown.tbt_current_compact;
  media.receive(arrow(8));
  assert.equal(shown.tbt_current_compact, current);
  media.hold();
  media.reset();
  t.mock.timers.tick(10_000);
  assert.equal(shown.tbt_current_compact, undefined);
  assert.equal(resolveObjectURL(current), undefined);
});

test('D03 waits for a keyframe, serializes MSE writes and isolates old sessions', t => {
  let source;
  let plays = 0;
  const writes = [];
  const buffer = Object.assign(new EventTarget(), {
    buffered: { length: 0 },
    appendBuffer(bytes) { this.updating = true; writes.push(Buffer.from(bytes).toString('ascii', 4, 8)); },
  });
  globalThis.ManagedMediaSource = class extends EventTarget {
    static isTypeSupported(mime) { return mime.includes('avc1.'); }
    addSourceBuffer() { return buffer; }
  };
  t.after(() => { delete globalThis.ManagedMediaSource; });
  t.mock.method(URL, 'createObjectURL', value => { source = value; return 'blob:map'; });
  const video = Object.assign(new EventTarget(), {
    pause() { this.dispatchEvent(new Event('pause')); }, load() {}, async play() { plays++; }, removeAttribute(name) { delete this[name]; },
  });
  const media = createNaviMedia(video, { failed: assert.fail, overlay() {} });
  const init = wire({ ...map, messageType: 2, mime: 'video/mp4; codecs="avc1.42E01E"' },
    Buffer.from('\0\0\0\x08ftyp\0\0\0\x08moov'));
  const segment = (sequence, flags) => wire({ ...map, messageType: 3, sequence, flags },
    Buffer.from('\0\0\0\x08moof\0\0\0\x08mdat'));
  media.receive(init);
  source.dispatchEvent(new Event('sourceopen'));
  media.receive(segment(0, 0));
  media.receive(segment(1, 1));
  media.receive(segment(1, 1));
  assert.deepEqual(writes, ['ftyp']);
  for (let i = 0; i < 2; i++) {
    buffer.updating = false;
    buffer.dispatchEvent(new Event('updateend'));
  }
  assert.deepEqual(writes, ['ftyp', 'moof']);
  // Rotation moves the element, which pauses it. Playback resumes without a new stream.
  globalThis.document = { hidden: false };
  t.after(() => { delete globalThis.document; });
  assert.equal(plays, 1);
  video.pause();
  assert.equal(plays, 2);
  media.receive(wire({ ...image, ...clear, sessionId: 'B' }));
  assert.equal(video.src, undefined);
  assert.equal(plays, 2, 'an intended stop stays stopped');
  source.dispatchEvent(new Event('sourceclose'));
  buffer.dispatchEvent(new Event('error'));
});
