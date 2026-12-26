import { maxBackupSize } from '@/shared/lib/backup-image';
import { digest } from './checksum';

const alphabet = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ $%*+-./:';
const utf8 = new TextEncoder();
const decoder = new TextDecoder('utf-8', { fatal: true });

function check(valid: unknown): asserts valid {
  if (!valid) throw new Error('backupInvalid');
}
function hex(bytes: Uint8Array) {
  return Array.from(bytes, b => b.toString(16).padStart(2,'0')).join('').toUpperCase();
}

function encode45(bytes: Uint8Array) {
  let out = '';
  for (let i = 0; i < bytes.length; i += 2) {
    const pair = i + 1 < bytes.length;
    const n = pair ? bytes[i]*256 + bytes[i+1] : bytes[i];
    out += alphabet[n%45] + alphabet[Math.floor(n/45)%45];
    if (pair) out += alphabet[Math.floor(n/2025)];
  }
  return out;
}

function decode45(text: string) {
  const bytes: number[] = [];
  for (let i = 0; i < text.length; i += 3) {
    const part = text.slice(i, i+3);
    check(part.length >= 2);
    let value = 0;
    for (const digit of [...part].reverse()) {
      const index = alphabet.indexOf(digit);
      check(index >= 0);
      value = value*45 + index;
    }
    check(value < (part.length === 3 ? 65536 : 256));
    if (part.length === 3) bytes.push(value >> 8);
    bytes.push(value & 255);
  }
  return Uint8Array.from(bytes);
}

// As on the device, collisions go in the named fallback section.
function keys(names: string[], size: number, legacy = false) {
  const result = new Map<string, string | null>();
  for (const name of names) {
    const bytes = digest(utf8.encode(name)).slice(0,size);
    const code = legacy ? btoa(String.fromCharCode(...bytes)).replaceAll('+','-').replaceAll('/','_') : hex(bytes);
    result.set(code, result.has(code) ? null : name);
  }
  return result;
}

export async function encodeBackup(values: Record<string,string | number>) {
  const names = Object.keys(values).sort();
  const codes = keys(names,2);
  const out = [4,2,...digest(utf8.encode('\x02' + names.join('\n'))).slice(0,4)];
  function integer(value: number) {
    while (value >= 128) {
      out.push(128 | (value & 127));
      value = Math.floor(value / 128);
    }
    out.push(value);
  }
  function string(value: string) {
    const bytes = utf8.encode(value);
    integer(bytes.length);
    out.push(...bytes);
  }
  function write(value: string | number) {
    if (value === '') out.push(0);
    else if (value === 0 || value === 1) out.push(value+1);
    else if (typeof value === 'number' && Number.isSafeInteger(value)) {
      out.push(3);
      integer(value >= 0 ? value*2 : -value*2-1);
    } else {
      out.push(4);
      string(String(value));
    }
  }
  const fallback = new Set(names);
  const unique = [...codes.values()].filter((key): key is string => key !== null);
  integer(unique.length);
  for (const key of unique) {
    out.push(...digest(utf8.encode(key)).slice(0,2));
    write(values[key]);
    fallback.delete(key);
  }
  integer(fallback.size);
  for (const key of fallback) {
    string(key);
    write(values[key]);
  }
  const stream = new Blob([Uint8Array.from(out)]).stream().pipeThrough(new CompressionStream('deflate'));
  const bytes = new Uint8Array(await new Response(stream).arrayBuffer());
  return 'CQR4:' + encode45(bytes) + ':' + hex(digest(bytes).slice(0,6));
}

function unpack(data: Uint8Array, version: number, names: string[]) {
  check(data[0] === version && data[1] === 2);
  const codes = keys(names,data[1]);
  let offset = 6;
  const read = (size: number) => {
    const start = offset;
    offset += size;
    check(offset <= data.length);
    return data.subarray(start,offset);
  };
  function integer() {
    let n = 0;
    for (let i = 0; i < 8; i++) {
      const byte = read(1)[0];
      n += (byte & 127) * 128**i;
      check(Number.isSafeInteger(n));
      if (byte < 128) return n;
    }
    throw new Error('backupInvalid');
  }
  const string = () => decoder.decode(read(integer()));
  const value = () => {
    const tag = read(1)[0];
    if (tag < 3) return ['', '0', '1'][tag];
    if (tag === 4) return string();
    check(tag === 3);
    const n = integer();
    return String(n%2 ? -(n+1)/2 : n/2);
  };
  const values: Record<string,unknown> = Object.create(null);
  for (let i = integer(); i > 0; i--) {
    const code = hex(read(data[1]));
    values[codes.get(code) ?? '#' + code] = value();
  }
  for (let i = integer(); i > 0; i--) values[string()] = value();
  check(offset === data.length);
  return values;
}

async function inflate(bytes: Uint8Array<ArrayBuffer>, version: number) {
  let decompressor: DecompressionStream;
  try {
    decompressor = new DecompressionStream(version === 3 ? 'brotli' as CompressionFormat : 'deflate');
  } catch {
    throw new Error('backupCompression');
  }
  const reader = new Blob([bytes]).stream().pipeThrough(decompressor).getReader();
  const buffer = new Uint8Array(maxBackupSize);
  let size = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) return buffer.subarray(0,size);
    if (size + value.length > maxBackupSize) {
      await reader.cancel();
      throw new Error('backupInvalid');
    }
    buffer.set(value,size);
    size += value.length;
  }
}

function record(value: unknown): Record<string,unknown> {
  check(value && typeof value === 'object' && !Array.isArray(value));
  return value as Record<string,unknown>;
}

export async function decodeBackup(text: string, names: string[]) {
  check(text.length <= maxBackupSize);
  const payload = text.trim();
  if (payload.startsWith('{')) {
    const obj = record(JSON.parse(payload));
    return 'values' in obj ? record(obj.values) : obj;
  }
  check(/^CQR[1-4]/.test(payload) && payload.length <= 8192);
  const version = Number(payload[3]);
  const separator = version > 2 ? ':' : '.';
  const end = payload.lastIndexOf(separator);
  check(payload[4] === separator && end > 5);
  const encoded = payload.slice(5,end);
  const bytes = version > 2 ? decode45(encoded) :
    Uint8Array.from(atob(encoded.replaceAll('-','+').replaceAll('_','/')), c => c.charCodeAt(0));
  if (hex(digest(bytes).slice(0,version === 1 ? 8 : 6)) !== payload.slice(end+1).toUpperCase()) {
    throw new Error('backupChecksum');
  }
  const raw = await inflate(bytes,version);
  if (version > 2) return unpack(raw,version,names);
  const envelope = JSON.parse(decoder.decode(raw));
  if (version === 1) {
    check(envelope.type === 'params_backup' && envelope.version <= 1);
    return record(envelope.values);
  }
  const [v,pairs,named] = Array.isArray(envelope) ? envelope : [envelope.v,envelope.d,envelope.n];
  check(v <= 4 && Array.isArray(pairs));
  const codes = keys(names,3,true);
  const result: Record<string,unknown> = Object.create(null);
  for (const pair of pairs) {
    check(Array.isArray(pair) && pair.length === 2);
    result[codes.get(pair[0]) ?? '#' + pair[0]] = pair[1];
  }
  return Object.assign(result,record(named ?? {}));
}
