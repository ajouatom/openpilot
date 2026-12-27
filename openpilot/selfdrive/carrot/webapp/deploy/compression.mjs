import assert from 'node:assert/strict';
import { brotliDecompressSync, gunzipSync } from 'node:zlib';

// Match the server's Vite names, including dotted stems and base64url hashes.
export const compressible = /^static\/(?:support\/)?assets\/(?:[\w-]{1,128}\.)*[\w-]{1,128}-[\w-]{8}\.(?:js|css|svg|ttf|wasm)$/;

export function verifyVariant(name, original, bytes) {
  assert.ok(original && bytes.length > 0 && bytes.length < original.length, 'missing or invalid original for ' + name);
  const decode = name.endsWith('.br') ? brotliDecompressSync : gunzipSync;
  const { buffer, engine } = decode(bytes, { maxOutputLength: original.length, info: true });
  assert.ok(engine.bytesWritten === bytes.length && buffer.equals(original), 'invalid encoding for ' + name);
}
