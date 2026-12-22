// Unpacked Cap'n Proto streams: a padded segment table followed by 64-bit words.
// Retain at most one message, even when a decompressor splits a header or word.
const maxSegments = 512;
const maxMessageBytes = 16 * 1024 * 1024;

function tableSize(count: number) {
  return Math.ceil((count + 1) / 2) * 8;
}

/** Borrowed views for a synchronous consumer. Copy decoded values before returning. */
export type LogEvent = {
  bytes: Uint8Array;
  logMonoTime: bigint;
  discriminant: number;
  valid: boolean;
  /** Only call for union members whose schema type is a struct. */
  payload: () => Struct | undefined;
};

export type Struct = {
  data: DataView;
  child: (slot: number) => Struct | undefined;
};

function check(view: DataView | undefined, start: number, length: number): asserts view is DataView {
  if (!view || start < 0 || start + length > view.byteLength) throw new Error('Invalid log segment reference');
}

function struct(segments: DataView[], segment: DataView, pointer: number): Struct | undefined {
  check(segment, pointer, 8);
  let low = segment.getUint32(pointer, true);
  let high = segment.getUint32(pointer + 4, true);
  if (!low && !high) return undefined;

  let target: number;
  if ((low & 3) === 2) {
    // One-word landing pad contains a near pointer. A two-word pad contains
    // the object's absolute far address and a separate zero-offset tag.
    const pad = segments[high];
    const offset = (low >>> 3) * 8;
    const doubleFar = (low & 4) !== 0;
    check(pad, offset, doubleFar ? 16 : 8);
    low = pad.getUint32(offset, true);
    high = pad.getUint32(offset + 4, true);
    if (doubleFar) {
      if ((low & 7) !== 2) throw new Error('Invalid log landing pad');
      segment = segments[high];
      target = (low >>> 3) * 8;
      low = pad.getUint32(offset + 8, true);
      if (low !== 0) throw new Error('Invalid log struct tag');
      high = pad.getUint32(offset + 12, true);
    } else {
      segment = pad;
      target = offset + 8 + (low >> 2) * 8;
    }
  } else {
    target = pointer + 8 + (low >> 2) * 8;
  }
  if ((low & 3) !== 0) throw new Error('Expected a log struct');
  const dataBytes = (high & 0xffff) * 8;
  const pointers = high >>> 16;
  check(segment, target, dataBytes + pointers * 8);
  return {
    data: new DataView(segment.buffer, segment.byteOffset + target, dataBytes),
    child(slot) {
      if (!Number.isInteger(slot) || slot < 0 || slot >= pointers) return undefined;
      return struct(segments, segment, target + dataBytes + slot * 8);
    },
  };
}

function decode(bytes: Uint8Array, count: number, tableBytes: number): LogEvent {
  const table = new DataView(bytes.buffer, bytes.byteOffset, tableBytes);
  const segments: DataView[] = [];
  let offset = tableBytes;
  for (let i = 0; i < count; i++) {
    const size = table.getUint32(4 + i * 4, true) * 8;
    segments.push(new DataView(bytes.buffer, bytes.byteOffset + offset, size));
    offset += size;
  }
  // openpilot/cereal/log.capnp Event: UInt64 slot 0, discriminant UInt16 slot 4,
  // valid bit 80 with a true default (XOR on wire), union payload pointer 0.
  const root = struct(segments, segments[0], 0);
  if (!root || root.data.byteLength < 16) throw new Error('Invalid log event');
  return {
    bytes,
    logMonoTime: root.data.getBigUint64(0, true),
    discriminant: root.data.getUint16(8, true),
    valid: !(root.data.getUint8(10) & 1),
    payload: () => root.child(0),
  };
}

export class FramedLog {
  private buffer = new Uint8Array(tableSize(maxSegments));
  private used = 0;
  private count = 0;
  private tableBytes = 0;
  private messageBytes = 0;

  push(chunk: Uint8Array, onEvent: (event: LogEvent) => void) {
    let offset = 0;
    while (offset < chunk.length) {
      const goal = this.messageBytes || this.tableBytes || 8;
      const take = Math.min(goal - this.used, chunk.length - offset);
      this.buffer.set(chunk.subarray(offset, offset + take), this.used);
      offset += take;
      this.used += take;
      if (this.used < goal) return;
      if (!this.messageBytes) {
        const table = new DataView(this.buffer.buffer, 0, this.used);
        this.count = table.getUint32(0, true) + 1;
        if (this.count > maxSegments) throw new Error('Too many log segments');
        this.tableBytes = tableSize(this.count);
        if (this.used < this.tableBytes) continue;
        let size = this.tableBytes;
        for (let i = 0; i < this.count; i++) size += table.getUint32(4 + i * 4, true) * 8;
        if (!table.getUint32(4, true) || size > maxMessageBytes) throw new Error('Invalid log message size');
        this.messageBytes = size;
        if (size > this.buffer.length) {
          const larger = new Uint8Array(Math.min(maxMessageBytes, Math.max(size, this.buffer.length * 2)));
          larger.set(this.buffer.subarray(0, this.used));
          this.buffer = larger;
        }
      } else {
        onEvent(decode(this.buffer.subarray(0, this.used), this.count, this.tableBytes));
        this.used = this.tableBytes = this.messageBytes = 0;
      }
    }
  }

  finish() {
    if (this.used) throw new Error('Truncated log event');
  }
}
