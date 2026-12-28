// Native Carrot Navi publisher → isolated reader → Rust WebSockets → Chromium.
import assert from 'node:assert/strict';
import { setTimeout as delay } from 'node:timers/promises';
import { createRequire } from 'node:module';
import { request } from 'node:http';
import { join } from 'node:path';

/** Status of a handshake with exactly these headers. Closes the socket at once. */
function rawUpgrade(url, headers) {
  return new Promise((resolve, reject) => {
    const call = request(url, { headers });
    call.setTimeout(5000, () => call.destroy(new Error('upgrade timeout')));
    call.on('response', response => { response.resume(); resolve(response.statusCode); });
    call.on('upgrade', (response, socket) => { socket.destroy(); resolve(response.statusCode); });
    call.on('error', reject);
    call.end();
  });
}

const video = 'video.drive-navi__video';
const image = 'img[data-overlay=tbt_current_compact]';
const instruction = page => page.locator('.drive-navi__instruction').filter({ hasText: 'Turn left' });

async function guidance(page) {
  await instruction(page).waitFor();
  await page.locator(image).waitFor();
  await page.waitForFunction(selector => {
    const arrow = document.querySelector(selector);
    return arrow?.naturalWidth === 64 && arrow.naturalHeight === 16;
  }, image);
}

async function playing(page) {
  await guidance(page);
  await page.locator(video).waitFor();
  const since = await page.locator(video).evaluate(el => el.currentTime);
  await page.waitForFunction(({ video, since }) => {
    const el = document.querySelector(video);
    if (el?.videoWidth !== 160 || el.videoHeight !== 96 || el.paused || el.currentTime <= since + 0.1) return false;
    const { totalVideoFrames, droppedVideoFrames } = el.getVideoPlaybackQuality();
    return totalVideoFrames - droppedVideoFrames >= 3;
  }, { video, since });
  return page.locator(video).getAttribute('src');
}

async function cleared(page) {
  await page.locator(video + '[src]').waitFor({ state: 'detached' });
  await page.locator(image).waitFor({ state: 'detached' });
}

async function replaced(page) {
  await page.locator('.drive-navi__takeover').waitFor();
  await cleared(page);
}

export async function verifyNavi(browser, base, send, clusterHud) {
  const context = await browser.newContext({ viewport: { width: 409, height: 805 } });
  context.setDefaultTimeout(10000);
  const errors = [];
  const shots = process.env.CARROT_SCREENSHOTS;
  await context.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });
  async function inspect(page, name) {
    for (const pane of await page.locator('.device-pane').all()) {
      assert.ok(await pane.evaluate(el => el.scrollWidth <= el.clientWidth + 1), 'no horizontal pane overflow');
    }
    if (shots) await page.screenshot({ path: join(shots, name + '.png') });
    assert.deepEqual(await page.evaluate(async () => {
      const results = await window.axe.run();
      return results.violations.map(({ id, nodes }) => [id, nodes.map(node => node.target)]);
    }), []);
  }
  context.on('page', page => page.on('pageerror', error => errors.push(error.message)));

  async function slots(expected) {
    const deadline = Date.now() + 10000;
    let actual = await send('slots');
    while (actual !== expected && Date.now() < deadline) {
      await delay(50);
      actual = await send('slots');
    }
    assert.equal(actual, expected, 'Carrot Navi state and media reader slots');
  }

  async function streamAllowed(expected) {
    const deadline = Date.now() + 10000;
    do {
      const status = await context.request.get(base + '/api/v1/navi/status');
      if (status.ok() && (await status.json()).streamAllowed === expected) return;
      await delay(100);
    } while (Date.now() < deadline);
    assert.fail('native reader streamAllowed should be ' + expected);
  }

  async function publish(command) {
    assert.equal(await send(command), 'ok', command);
  }

  async function status(path = '/api/carrot_navi/status') {
    const response = await context.request.get(base + path);
    assert.equal(response.status(), 200);
    return response.json();
  }

  async function legacyReports() {
    const url = base + '/api/carrot_navi/client_diagnostic';
    const headers = { Origin: base, 'X-Forwarded-For': '192.0.2.1' };
    assert.equal((await context.request.post(url, { data: {} })).status(), 403);
    assert.equal((await context.request.post(url, { headers, data: [] })).status(), 400);
    assert.equal((await context.request.post(url, { headers, data: { large: 'x'.repeat(8192) } })).status(), 413);
    const data = { decoderMode: 'legacy', peer: 'spoofed', ageMs: -1 };
    assert.equal((await context.request.post(url, { headers, data })).status(), 200);
    const { clientDiagnostics, mapStream } = await status('/api/v1/navi/status');
    assert.equal(clientDiagnostics.length, 1);
    assert.equal(clientDiagnostics[0].peer, '127.0.0.1');
    assert.ok(clientDiagnostics[0].ageMs >= 0);
    assert.equal(clientDiagnostics[0].decoderMode, 'legacy');
    assert.equal(mapStream.webPipeline.active, false);
    const upgrade = {
      Upgrade: 'websocket', Connection: 'Upgrade', 'Sec-WebSocket-Version': '13',
      'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==',
    };
    for (const channel of ['state?client_id=cavdy-navdy&takeover=1', 'media?client_id=cavdy-navdy&map=1&profile=cavdy_hud']) {
      const open = (path, headers) => rawUpgrade(base + path + channel, { ...upgrade, ...headers });
      const legacy = '/ws/carrot_navi/';
      assert.equal(await open(legacy, { Origin: 'http://other.invalid' }), 403);
      assert.equal(await open(legacy, { 'Sec-Fetch-Site': 'cross-site' }), 403);
      assert.equal(await open('/api/v1/navi/'), 403, 'v1 always needs the web Origin');
      assert.equal(await rawUpgrade(base + legacy + channel.replace('cavdy-navdy', 'other'), upgrade), 403);
    }
    // Cavdy's own client sends no Origin at all. It must get a real session.
    const accepted = await rawUpgrade(base + '/ws/carrot_navi/state?client_id=cavdy-navdy&takeover=1', upgrade);
    assert.equal(accepted, 101, 'the installed Cavdy client connects');
    await slots('0 0');
  }

  async function reported(playing) {
    const deadline = Date.now() + 8000;
    do {
      const { clientDiagnostics, mapStream } = await status();
      const report = clientDiagnostics[0];
      if (report?.mse?.hasFrame === playing && report.mediaPipeline === (playing ? 'server-fmp4' : 'image')) {
        assert.equal(clientDiagnostics.length, 1, 'latest sample replaces earlier report from this IP');
        assert.equal(report.peer, '127.0.0.1');
        assert.equal(report.mediaSocketState, 1);
        assert.ok(report.ageMs < 15000);
        assert.equal(mapStream.webPipeline.active, playing);
        assert.equal(mapStream.configPresent, playing);
        assert.equal(mapStream.webPipeline.initializationPresent, playing);
        assert.equal(mapStream.gopFrames, mapStream.webPipeline.gopSegments);
        if (playing) {
          assert.equal(report.mse.videoWidth, 160);
          assert.equal(report.mse.videoHeight, 96);
          assert.ok(report.mse.totalVideoFrames > 0);
          assert.equal(mapStream.webPipeline.mode, 'server-fmp4');
          assert.ok(mapStream.configMessages > 0 && mapStream.frames >= mapStream.keyframes && mapStream.keyframes > 0);
          assert.ok(mapStream.gopFrames > 0 && mapStream.lastWireBytes > 9 && mapStream.lastSequence > 0);
          assert.ok(mapStream.lastSourceTimestampMs > 0 && mapStream.keyframeAgeMs >= 0);
          assert.equal(mapStream.sourceDeltaMs, 100);
        } else {
          assert.equal(mapStream.frames, 0);
        }
        return;
      }
      await delay(100);
    } while (Date.now() < deadline);
    assert.fail('expected a browser playback diagnostic in legacy status');
  }

  // Each command advances the fixture clock by 100 ms. Keep a single writer
  // active across tab changes so a new viewer must bootstrap from the host.
  async function publishing(command, check) {
    let running = true;
    const feed = (async () => {
      while (running) {
        await publish(command);
        await delay(100);
      }
    })();
    try {
      await Promise.race([feed, check()]);
    } finally {
      running = false;
      await feed;
    }
  }

  try {
    await slots('0 0');
    const first = await context.newPage();
    const sockets = [];
    first.on('websocket', ws => {
      if (new URL(ws.url()).pathname.startsWith('/api/v1/navi/')) sockets.push(ws);
    });
    await streamAllowed(true);
    await legacyReports();
    await first.goto(base + '/drive');
    await slots('1 0');
    await publishing('state', () => instruction(first).waitFor());
    await slots('1 1');
    await cleared(first);
    await publishing('live', async () => {
      await first.locator('.drive-workspace[data-mode=split][data-orientation=vertical]').waitFor();
      const src = await playing(first);
      assert.match(src, /^blob:/);
      await reported(true);
      await inspect(first, 'navi-portrait');
      await first.setViewportSize({ width: 1024, height: 620 });
      await first.locator('.drive-workspace[data-mode=split][data-orientation=horizontal]').waitFor();
      assert.equal(await playing(first), src);
      await inspect(first, 'navi-landscape');
      assert.deepEqual(sockets.map(ws => new URL(ws.url()).pathname).sort(), ['/api/v1/navi/media', '/api/v1/navi/state']);
      assert.ok(sockets.every(ws => !ws.isClosed()));

      const second = await context.newPage();
      await second.goto(base + '/drive');
      await replaced(first);
      await playing(second);
      await first.locator('.drive-navi__takeover').click();
      await replaced(second);
      await playing(first);
      await second.close();
    });
    await slots('1 1');
    await publish('clear');
    await publishing('state', async () => {
      await cleared(first);
      await instruction(first).waitFor();
      const { mapStream, mapFresh } = await status();
      assert.equal(mapFresh, false);
      assert.equal(mapStream.webPipeline.active, false);
      assert.equal(mapStream.gopFrames, 0);
    });
    await publishing('live', () => playing(first));

    // Stop sending without an offline event. The expired route must disappear.
    await instruction(first).waitFor({ state: 'hidden' });
    await cleared(first);
    await slots('1 0');
    // Resume the same route without a new session or periodic config.
    await publishing('live', () => playing(first));
    // A disconnect should clear guidance well before the normal three-second TTL.
    await publishing('offline', () => instruction(first).waitFor({ state: 'hidden', timeout: 2000 }));
    await cleared(first);
    await first.locator('nav a[href="/logs"]:visible').click();
    await slots('0 0');
    await first.locator('nav a[href="/drive"]:visible').click();
    await slots('1 0');
    await publish('reset');
    await publishing('live', () => playing(first));
    await first.close();
    await slots('0 0');

    const fallback = await context.newPage();
    await fallback.setViewportSize({ width: 320, height: 680 });
    await fallback.emulateMedia({ colorScheme: 'light', reducedMotion: 'reduce' });
    await fallback.addInitScript(() => {
      delete window.ManagedMediaSource;
      delete window.MediaSource;
    });
    await fallback.goto(base + '/drive');
    assert.equal(await fallback.evaluate(() => !!(window.ManagedMediaSource || window.MediaSource)), false);
    await slots('1 0');
    await publish('reset');
    await publishing('live', async () => {
      await guidance(fallback);
      await reported(false);
    });
    assert.equal(await fallback.locator(video + '[src]').count(), 0);
    await inspect(fallback, 'navi-fallback');
    // Switching to the cluster releases both queues, including the image-only feed.
    clusterHud(true);
    await streamAllowed(false);
    assert.equal((await status()).error, 'stream_disabled');
    await slots('0 0');
    await cleared(fallback);
    await fallback.close();
    clusterHud(false);
    await streamAllowed(true);
    assert.deepEqual(errors, []);
    console.log('Host browser passed: Carrot Navi H.264, PNG, guidance, rotation, takeover, clear, expiry, re-entry, MSE fallback and detach');
  } finally {
    await context.close();
  }
}
