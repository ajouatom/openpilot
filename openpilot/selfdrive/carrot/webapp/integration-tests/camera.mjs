import assert from 'node:assert/strict';
import { once } from 'node:events';
import { writeFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { createServer as createTcpServer } from 'node:net';
import { join } from 'node:path';
import { buffer } from 'node:stream/consumers';
import { setTimeout as delay } from 'node:timers/promises';

const path = 'drive/diagnostics';
const metrics = { width: 1280, height: 720, frames: 45, dropped: 2 };
const attachment = { id: '456', filename: 'vision.json' };

async function listen(root, name, server) {
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  writeFileSync(join(root, name), String(server.address().port));
}

async function checkUpload({ route, contentType, body }, report) {
  assert.equal(route, 'POST /report?wait=true');
  const form = await new Response(body, { headers: { 'Content-Type': contentType } }).formData();
  assert.deepEqual([...form.keys()].sort(), ['files[0]', 'payload_json']);
  assert.deepEqual(JSON.parse(form.get('payload_json')), {
    allowed_mentions: { parse: [] }, attachments: [{ ...attachment, id: 0 }],
  });
  const file = form.get('files[0]');
  assert.equal(file.name, attachment.filename);
  assert.equal(file.type, 'application/json');
  assert.ok(file.size <= 65536);
  assert.deepEqual(Buffer.from(await file.arrayBuffer()), Buffer.from(JSON.stringify(report, null, 2)));
}

async function verifyDelivery(api, requests, stopped) {
  const preview = path + '/report';
  const send = path + '/send';
  for (const bad of [{}, { ...metrics, width: -1 }, { ...metrics, dropped: 46 }, { ...metrics, frames: '1' }, { ...metrics, dongle_id: 'private' }])
    await api(preview, 'POST', bad, 400);
  const { id, report } = await api(preview, 'POST', metrics);
  assert.match(id, /^[0-9a-f]{32}$/);
  assert.ok(Number.isSafeInteger(report.captured_at_ms) && report.captured_at_ms > 0);
  assert.deepEqual(report, { captured_at_ms: report.captured_at_ms, status: stopped, browser: metrics });
  for (const bad of [{ id: 'bad' }, { id, report }, { id, url: 'https://example.invalid' }])
    await api(send, 'POST', bad, 400);
  await api(send, 'POST', { id: '0'.repeat(32) }, 404);
  assert.equal(requests.length, 0);

  // Change live state before sending. Even retries must use the approved snapshot.
  await api(path, 'POST', { action: 'start' });
  await api(send, 'POST', { id }, 502);
  await api(send, 'POST', { id }, 502);
  assert.deepEqual(await api(send, 'POST', { id }), { sent: true });
  await api(send, 'POST', { id }, 404);
  assert.equal(requests.length, 3);
  for (const request of requests) await checkUpload(request, report);
}

export async function verifyCamera(root, host) {
  const camera = createTcpServer(socket => socket.end());
  const requests = [];
  const receiver = createServer(async (req, res) => {
    requests.push({ route: req.method + ' ' + req.url, contentType: req.headers['content-type'], body: await buffer(req) });
    res.writeHead(requests.length === 1 ? 500 : 200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ id: '123', attachments: requests.length === 2 ? [] : [attachment] }));
  });
  try {
    await listen(root, 'camera-port', camera);
    await host('full', async api => {
      const features = (await api('capabilities')).supported_features;
      assert.ok(!features.includes('send_camera_report'));
      const { id } = await api(path + '/report', 'POST', metrics);
      await api(path + '/send', 'POST', { id }, 503);
    });
    await listen(root, 'report-port', receiver);
    await host('full', async api => {
      const features = (await api('capabilities')).supported_features;
      for (const name of ['read_camera_status', 'control_camera_test', 'create_camera_report', 'send_camera_report'])
        assert.ok(features.includes(name), name);
      for (const bad of [{ action: 'restart' }, { action: 'start', device: 'private' }])
        await api(path, 'POST', bad, 400);
      assert.equal((await api(path)).phase, 'idle');
      const start = await api(path, 'POST', { action: 'start' });
      assert.equal(start.phase, 'running');
      assert.equal(start.signaling, true);
      camera.close();
      let current = start;
      for (let i = 0; i < 16 && current.signaling; i++) {
        await delay(250);
        current = await api(path);
      }
      assert.equal(current.phase, 'running');
      assert.equal(current.signaling, false);
      const stopped = await api(path, 'POST', { action: 'stop' });
      const { elapsed_s, events } = stopped;
      assert.ok(Number.isInteger(elapsed_s) && elapsed_s >= 0 && elapsed_s <= 600);
      assert.deepEqual(stopped, { phase: 'stopped', elapsed_s, signaling: false, camera: 'unavailable', events });
      const running = { phase: 'running', camera: 'unavailable', signaling: false };
      const lost = events[1]?.elapsed_s;
      assert.ok(Number.isInteger(lost) && lost >= 0 && lost <= elapsed_s);
      assert.deepEqual(events, [
        { ...running, signaling: true, elapsed_s: 0 },
        { ...running, elapsed_s: lost },
        { ...running, phase: 'stopped', elapsed_s },
      ]);
      await verifyDelivery(api, requests, stopped);
    });
  } finally {
    if (camera.listening) camera.close();
    receiver.close();
  }
}
