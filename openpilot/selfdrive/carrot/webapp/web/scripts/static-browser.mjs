import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { join } from 'node:path';

export async function checkStatic(base, dir, packaged) {
  for (const file of packaged) {
    const url = base + file.slice('static'.length);
    const response = await fetch(url);
    const sidecar = /\.(br|gz)$/.exec(file);
    const elsewhere = file.startsWith('static/support/') || file.startsWith('static/recovery.html');
    if (elsewhere || sidecar) {
      // Only the original URL is public. The guest and recovery pages have listeners of their own.
      assert.equal(response.status, 404, file);
      assert.equal((await response.json()).code, 'NOT_FOUND');
      if (!elsewhere) {
        const coding = sidecar[1] === 'br' ? 'br' : 'gzip';
        const original = file.slice(0, -sidecar[0].length);
        const encoded = await fetch(base + original.slice('static'.length), {
          headers: { 'Accept-Encoding': coding },
        });
        assert.equal(encoded.status, 200, file);
        assert.equal(encoded.headers.get('content-encoding'), coding, file);
        assert.equal(encoded.headers.get('vary'), 'Accept-Encoding', file);
        // Fetch decodes the negotiated response before exposing the body.
        assert.ok(readFileSync(join(dir, original)).equals(Buffer.from(await encoded.arrayBuffer())), file);
      }
      continue;
    }
    assert.equal(response.status, 200, file);
    const etag = response.headers.get('etag');
    assert.ok(etag);
    assert.equal(response.headers.get('cache-control'), url.includes('/assets/') ? 'public, max-age=31536000, immutable' : 'no-cache');
    assert.equal((await fetch(url, { headers: { 'If-None-Match': etag } })).status, 304);
    await response.body.cancel();
  }
  const missing = await fetch(base + '/api/v1/unknown');
  assert.equal(missing.status, 404);
  assert.equal((await missing.json()).code, 'NOT_FOUND');
}
