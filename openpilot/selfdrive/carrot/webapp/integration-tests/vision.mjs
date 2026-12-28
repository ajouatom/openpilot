// Disposable upstream for the PC host. Only the Rust relay talks to this port.
import assert from 'node:assert/strict';
import { once } from 'node:events';
import { readFile } from 'node:fs/promises';
import { createServer } from 'node:http';
import { json } from 'node:stream/consumers';
import { visionConfigFixture, visionStatusFixture } from '../web/packages/protocol/test/vision-fixture.mjs';

export async function startVision() {
  const jpeg = await readFile(new URL('../web/apps/web/src/entities/logs/media/road-1.jpg', import.meta.url));
  const status = visionStatusFixture();
  let config = visionConfigFixture();
  const writes = [];
  const server = createServer(async (req, res) => {
    function send(value, code = 200) {
      const image = Buffer.isBuffer(value);
      const body = image ? value : Buffer.from(JSON.stringify(value));
      res.writeHead(code, {
        'Content-Type': image ? 'image/jpeg' : 'application/json',
        'Content-Length': body.length, 'Cache-Control': 'no-store',
      });
      res.end(body);
    }
    const route = req.method + ' ' + req.url;
    if (route === 'GET /api/status') return send(status);
    if (route === 'GET /api/config') return send(config);
    if (route === 'GET /api/snapshot?stream=wide' || route === 'GET /api/snapshot?stream=road') return send(jpeg);
    if (route === 'DELETE /api/config') {
      writes.push(route);
      config = visionConfigFixture();
      return send({ success: true });
    }
    if (route !== 'POST /api/config' && route !== 'POST /api/settings') return send({ error: 'unknown route' }, 404);
    const size = Number(req.headers['content-length']);
    if (!(size > 0 && size <= 65536) || req.headers['content-type'] !== 'application/json') {
      return send({ error: 'expected bounded JSON' }, 400);
    }
    const data = await json(req).catch(() => null);
    if (!data) return send({ error: 'invalid JSON' }, 400);
    writes.push(route);
    if (route === 'POST /api/config') {
      config = data;
      return send(config);
    }
    for (const key of ['threshold', 'smoothingSeconds', 'baseIntervalSeconds']) {
      if (key in data) status[key] = data[key];
    }
    status.lane.threshold = data.laneThreshold ?? status.lane.threshold;
    status.lane.intervalSeconds = data.laneIntervalSeconds ?? status.lane.intervalSeconds;
    send(status);
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  return {
    port: server.address().port,
    close: () => server.close(),
    verify() {
      assert.deepEqual(writes, ['POST /api/settings', 'POST /api/config', 'DELETE /api/config']);
    },
  };
}
