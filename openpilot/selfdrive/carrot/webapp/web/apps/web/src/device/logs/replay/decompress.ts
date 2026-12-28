import { Decompress } from 'fzstd';
import Bunzip from 'seek-bzip';

// seek-bzip uses byte arrays for scratch space and hex for six-byte markers.
// Its resizing Buffer API is not used with our own input and output streams.
class BrowserBuffer extends Uint8Array {
  override toString(encoding?: string) {
    if (encoding !== 'hex') return super.toString();
    return Array.from(this, byte => byte.toString(16).padStart(2, '0')).join('');
  }
}

const MiB = 1024 * 1024;
const compressedLimit = 128 * MiB;
const decodedLimit = 512 * MiB;
const windowLimit = 32 * MiB;
const blockLimit = 128 * 1024;
const pageSize = 64 * 1024;
type Next = () => Promise<Uint8Array | undefined>;
type Push = (chunk: Uint8Array) => void;

// Check each frame before fzstd can allocate its window, including frames
// following another frame in the same network chunk. Only stage one block.
async function zstd(next: Next, push: Push) {
  const block = new Uint8Array(18 + 3 + blockLimit + 4);
  const view = new DataView(block.buffer);
  let pending: Uint8Array = new Uint8Array(0);
  async function fill(start: number, end: number, allowEnd = false) {
    let at = start;
    while (at < end) {
      if (!pending.length) {
        const chunk = await next();
        if (!chunk) {
          if (allowEnd && at === start) return false;
          throw new Error('truncated zstd');
        }
        pending = chunk;
      }
      const size = Math.min(end - at, pending.length);
      block.set(pending.subarray(0, size), at);
      pending = pending.subarray(size);
      at += size;
    }
    return true;
  }

  let frames = 0;
  let blocks = 0;
  while (await fill(0, 5, true)) {
    if (++frames > 4096) throw new Error('too many zstd frames');
    const magic = view.getUint32(0, true);
    if (magic >= 0x184d2a50 && magic <= 0x184d2a5f) {
      await fill(5, 8);
      for (let left = view.getUint32(4, true); left > 0; left -= blockLimit) {
        await fill(0, Math.min(blockLimit, left));
      }
      continue;
    }
    const flags = block[4];
    // loggerd uses no external dictionary.
    if (magic !== 0xfd2fb528 || (flags & 0x0b)) throw new Error('invalid zstd header');
    const single = !!(flags & 32);
    const sizeFlag = flags >> 6;
    const sizeBytes = sizeFlag ? 1 << sizeFlag : Number(single);
    const offset = single ? 5 : 6;
    let header = offset + sizeBytes;
    await fill(5, header);
    let expected = sizeFlag === 1 ? 256 : 0;
    for (let i = 0; i < sizeBytes; i++) expected += block[offset + i] * 256 ** i;
    const window = single ? expected : (1 + (block[5] & 7) / 8) * 2 ** (10 + (block[5] >> 3));
    if (window > windowLimit || expected > decodedLimit) throw new RangeError('zstd size limit');

    let decoded = 0;
    const decoder = new Decompress(chunk => {
      decoded += chunk.length;
      if (sizeBytes && decoded > expected) throw new Error('invalid zstd size');
      push(chunk);
    });
    for (;;) {
      if (++blocks > 16384) throw new Error('too many zstd blocks');
      await fill(header, header + 3);
      const last = !!(block[header] & 1);
      const type = (block[header] >> 1) & 3;
      const size = (view.getUint16(header, true) >> 3) | (block[header + 2] << 13);
      if (type === 3 || size > Math.min(window, blockLimit)) throw new Error('invalid zstd block');
      // fzstd consumes the optional checksum but does not verify its value.
      const end = header + 3 + (type === 1 ? 1 : size) + (last && (flags & 4) ? 4 : 0);
      await fill(header + 3, end);
      // fzstd may retain a short initial chunk until 18 bytes are available.
      decoder.push(end < 18 && !last ? block.slice(0, end) : block.subarray(0, end), last);
      if (last) break;
      header = 0;
    }
    if (sizeBytes && decoded !== expected) throw new Error('invalid zstd size');
  }
}

async function bzip2(next: Next, push: Push) {
  // seek-bzip reads synchronously. Page the compressed input to avoid a second
  // full-size concatenation and to bound metadata even for tiny network reads.
  const pages: Uint8Array[] = [];
  let length = 0;
  for (let chunk = await next(); chunk; chunk = await next()) {
    for (let start = 0; start < chunk.length;) {
      const at = length % pageSize;
      if (!at) pages.push(new Uint8Array(pageSize));
      const size = Math.min(pageSize - at, chunk.length - start);
      pages[pages.length - 1].set(chunk.subarray(start, start + size), at);
      length += size;
      start += size;
    }
  }
  let pos = 0;
  const source = {
    readByte() {
      if (pos >= length) throw new Error('truncated bzip2');
      const index = pos++;
      return pages[Math.floor(index / pageSize)][index % pageSize];
    },
    read(buffer: Uint8Array, offset: number, count: number) {
      for (let i = 0; i < count; i++) buffer[offset + i] = this.readByte();
      return count;
    },
  };
  let output = new Uint8Array(pageSize);
  let used = 0;
  const sink = {
    writeByte(value: number) {
      output[used++] = value;
      if (used === output.length) {
        push(output);
        output = new Uint8Array(pageSize);
        used = 0;
      }
    },
  };
  // The CommonJS decoder references Buffer only during its synchronous call.
  const install = !('Buffer' in globalThis);
  if (install) Object.defineProperty(globalThis, 'Buffer', { value: BrowserBuffer, configurable: true });
  try {
    // Deliberately omit source.eof(). seek-bzip otherwise accepts EOF at a
    // block boundary without reading the stream terminator and checking CRC.
    while (pos < length) Bunzip.decode(source, sink);
  } finally {
    if (install) Reflect.deleteProperty(globalThis, 'Buffer');
  }
  if (used) push(output.subarray(0, used));
}

export async function decodeLog(stream: ReadableStream<Uint8Array>, format: 'raw' | 'zstd' | 'bzip2', push: Push): Promise<void> {
  const reader = stream.getReader();
  let input = 0;
  let output = 0;
  async function next() {
    for (;;) {
      const { value, done } = await reader.read();
      if (done) return;
      input += value.length;
      if (input > (format === 'raw' ? decodedLimit : compressedLimit)) throw new RangeError('log input limit');
      if (value.length) return value;
    }
  }
  function emit(chunk: Uint8Array) {
    output += chunk.length;
    if (output > decodedLimit) throw new RangeError('log output limit');
    if (chunk.length) push(chunk);
  }
  try {
    if (format === 'zstd') await zstd(next, emit);
    else if (format === 'bzip2') await bzip2(next, emit);
    else if (format === 'raw') {
      for (let chunk = await next(); chunk; chunk = await next()) emit(chunk);
    } else throw new Error('unknown log format');
    if (!output) throw new Error('empty log');
  } catch (error) {
    void reader.cancel(error).catch(() => {});
    throw error;
  } finally {
    reader.releaseLock();
  }
}
