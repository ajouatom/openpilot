import assert from 'node:assert/strict';
import { Buffer } from 'node:buffer';
import test from 'node:test';
import { constants, zstdCompressSync } from 'node:zlib';
import { decodeLog } from '../apps/web/src/device/logs/replay/decompress.ts';

// Python bz2.compress(b'carState\x00' * 9300), longer than one output page.
const bz = Buffer.from('QlpoOTFBWSZTWZhJctAAWtHDgEAACAAqABQAIABwQwAUqBp0khHiSEeJIRhJCOkkI0SQjCSEYSQjRJCPi7kinChITCS5aAA=', 'base64');
const plain = Buffer.from('carState\0'.repeat(9300));
const zst = zstdCompressSync(plain);

async function decode(format, bytes, stride = Infinity) {
  const chunks = [];
  let at = 0;
  const stream = new ReadableStream({
    pull(controller) {
      if (at >= bytes.length) return controller.close();
      controller.enqueue(bytes.subarray(at, at + stride));
      at += stride;
    },
  });
  try {
    await decodeLog(stream, format, part => chunks.push(part));
    return Buffer.concat(chunks);
  } finally {
    assert.equal(stream.locked, false);
  }
}

test('L07 raw and concatenated zstd members survive arbitrary chunk boundaries', async () => {
  const log = Buffer.concat(Array(8).fill(plain));
  const encoded = zstdCompressSync(log, { params: {
    [constants.ZSTD_c_contentSizeFlag]: 0,
    [constants.ZSTD_c_checksumFlag]: 1,
  } });
  const tiny = zstdCompressSync(Buffer.from('x'));
  const skip = Buffer.from('502a4d1803000000010203', 'hex');
  const bytes = Buffer.concat([tiny, zst, skip, encoded]);
  const expected = Buffer.concat([Buffer.from('x'), plain, log]);
  assert.deepEqual(await decode('raw', expected, 65535), expected);
  for (const stride of [1, 11, Infinity]) assert.deepEqual(await decode('zstd', bytes, stride), expected);
  await assert.rejects(decode('zstd', encoded.subarray(0, -1)), /truncated/);
});

test('L07 checks zstd headers and sizes before allocating, even in later frames', async () => {
  for (const hex of [
    '28b52ffd00ff', // oversized window
    '28b52ffda0ffffff7f', // oversized single segment
    '28b52ffd200209000061', // one raw byte, declared two
    '28b52ffd2001070000', // reserved block
    '502a4d180400000000', // truncated skippable frame
    '28b5', // partial frame header
  ]) {
    await assert.rejects(decode('zstd', Buffer.concat([zst, Buffer.from(hex, 'hex')])));
  }
});

test('L07 bzip2 checks every member CRC, requires its trailer and restores worker globals', async () => {
  const descriptor = Object.getOwnPropertyDescriptor(globalThis, 'Buffer');
  Reflect.deleteProperty(globalThis, 'Buffer');
  try {
    assert.deepEqual(await decode('bzip2', Buffer.concat([bz, bz]), 1), Buffer.concat([plain, plain]));
    assert.equal('Buffer' in globalThis, false);
    const badCrc = Buffer.from(bz);
    badCrc[10] ^= 1;
    for (const bad of [badCrc, bz.subarray(0, -1), bz.subarray(0, 4)]) {
      await assert.rejects(decode('bzip2', Buffer.concat([bz, bad])));
      assert.equal('Buffer' in globalThis, false);
    }
  } finally {
    Object.defineProperty(globalThis, 'Buffer', descriptor);
  }
});

test('L07 empty input fails and consumer failure cancels the source without holding a lock', async () => {
  for (const format of ['raw', 'zstd', 'bzip2']) await assert.rejects(decode(format, Buffer.alloc(0)));
  const error = new Error('parser stopped');
  let cancelled;
  const source = new ReadableStream({
    pull(controller) { controller.enqueue(zst); },
    cancel(reason) { cancelled = reason; },
  });
  await assert.rejects(decodeLog(source, 'zstd', () => { throw error; }), error);
  assert.equal(cancelled, error);
  assert.equal(source.locked, false);
});

test('L07 limits cumulative bytes, including skipped zstd frames', async () => {
  const chunk = new Uint8Array(1024 * 1024);
  for (const format of ['raw', 'zstd']) {
    let cancelled = false;
    let delivered = 0;
    let remaining = format === 'raw' ? 514 : 130;
    const source = new ReadableStream({
      start(controller) {
        if (format === 'zstd') controller.enqueue(Buffer.from('502a4d18ffffffff', 'hex'));
      },
      pull(controller) {
        if (remaining-- > 0) controller.enqueue(chunk);
        else controller.close();
      },
      cancel() { cancelled = true; },
    });
    await assert.rejects(decodeLog(source, format, part => { delivered += part.length; }), RangeError);
    assert.equal(delivered, format === 'raw' ? 512 * chunk.length : 0);
    assert.equal(cancelled, true);
    assert.equal(source.locked, false);
  }
});
