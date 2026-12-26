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
  /** For List(Struct) union members, visit each element's data section. */
  readList: (visit: Visitor) => void;
};

type Visitor = (data: DataView) => void;

export type Struct = {
  data: DataView;
  child: (slot: number) => Struct | undefined;
  readList: (slot: number, visit: Visitor) => void;
};

// Scalar slot offsets are in units of the field type. Older schemas may
// have shorter data sections. Treat missing or non-finite readings as absent.
export function bit(data: DataView, slot: number) {
  if (slot < data.byteLength * 8) return Boolean(data.getUint8(slot >> 3) & (1 << (slot & 7)));
}

export function i16(data: DataView, slot: number) {
  if ((slot + 1) * 2 <= data.byteLength) return data.getInt16(slot * 2, true);
}

export function float(data: DataView, slot: number) {
  if ((slot + 1) * 4 > data.byteLength) return;
  const value = data.getFloat32(slot * 4, true);
  if (Number.isFinite(value)) return value;
}

function check(view: DataView | undefined, start: number, length: number): asserts view is DataView {
  if (!view || start < 0 || start + length > view.byteLength) throw new Error('Invalid log segment reference');
}

function resolve(segments: DataView[], segment: DataView, pointer: number) {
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
      if (low !== 0 && low !== 1) throw new Error('Invalid log object tag');
      high = pad.getUint32(offset + 12, true);
    } else {
      segment = pad;
      target = offset + 8 + (low >> 2) * 8;
    }
  } else {
    target = pointer + 8 + (low >> 2) * 8;
  }
  return { segment, target, kind: low & 3, high };
}

// Event.onroadEvents is an inline-composite list.
// Bound traversal separately from byte size, including zero-stride tags.
function readList(segments: DataView[], source: DataView, pointer: number, visit: Visitor) {
  const ref = resolve(segments, source, pointer);
  if (!ref) return; // A null list pointer has the empty list as its default.
  const { segment, target, kind, high } = ref;
  if (kind !== 1 || (high & 7) !== 7) throw new Error('Expected a log struct list');
  const words = high >>> 3; // excludes the tag word
  check(segment, target, (1 + words) * 8);
  const tag = segment.getUint32(target, true);
  const count = tag >>> 2;
  const dataWords = segment.getUint16(target + 4, true);
  const stride = dataWords + segment.getUint16(target + 6, true);
  if ((tag & 3) || count > 4096 || (count && !dataWords) || count * stride > words) {
    throw new Error('Invalid log struct list');
  }
  for (let i = 0; i < count; i++) {
    visit(new DataView(segment.buffer, segment.byteOffset + target + 8 + i * stride * 8, dataWords * 8));
  }
}

function struct(segments: DataView[], source: DataView, pointer: number): Struct | undefined {
  const ref = resolve(segments, source, pointer);
  if (!ref) return;
  const { segment, target, kind, high } = ref;
  if (kind !== 0) throw new Error('Expected a log struct');
  const dataBytes = (high & 0xffff) * 8;
  const pointers = high >>> 16;
  check(segment, target, dataBytes + pointers * 8);
  return {
    data: new DataView(segment.buffer, segment.byteOffset + target, dataBytes),
    child(slot) {
      if (!Number.isInteger(slot) || slot < 0 || slot >= pointers) return undefined;
      return struct(segments, segment, target + dataBytes + slot * 8);
    },
    readList(slot, visit) {
      if (!Number.isInteger(slot) || slot < 0 || slot >= pointers) return;
      readList(segments, segment, target + dataBytes + slot * 8, visit);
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
    readList: visit => root.readList(0, visit),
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
