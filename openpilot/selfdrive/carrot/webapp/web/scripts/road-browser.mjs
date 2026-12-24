// Real browser peers. Only signaling crosses the Rust host and this loopback service.
import assert from 'node:assert/strict';
import { once } from 'node:events';
import { cameraLabels } from '../apps/web/src/device/drive/camera-labels.ts';
import { createServer } from 'node:http';
import { json } from 'node:stream/consumers';
import { setTimeout as delay } from 'node:timers/promises';

// Runs in the sending page. Keep the camera independent of UI and device hardware.
async function answer(sdp) {
  const pc = new RTCPeerConnection({ iceServers: [] });
  const canvas = document.createElement('canvas');
  const ctx = canvas.getContext('2d');
  let frame = 0;
  const timer = setInterval(() => {
    ctx.fillStyle = `hsl(${frame++ * 10} 80% 50%)`;
    ctx.fillRect(0, 0, canvas.width, canvas.height);
  }, 80);
  const stream = canvas.captureStream(12);
  const [track] = stream.getVideoTracks();
  pc.ondatachannel = ({ channel }) => {
    window.channel = channel;
    channel.onclose = () => {
      clearInterval(timer);
      track.stop();
      pc.close();
    };
  };
  await pc.setRemoteDescription({ type: 'offer', sdp });
  pc.addTrack(track, stream);
  const gathered = new Promise(resolve => {
    pc.onicecandidate = event => { if (!event.candidate) resolve(); };
  });
  await pc.setLocalDescription(await pc.createAnswer());
  await gathered;
  return pc.localDescription.toJSON();
}

// Echo the actual compositor RTP clock through the sending peer's unordered
// channel. The isolated publisher identifies its road exposures as frame 42.
async function verifyHud(page, sender, video, publishing) {
  const speed = page.locator('.drive-stage[data-phase=live] .chud-t-speed');
  // Path, lane lines and the vehicle ahead, painted on the road picture itself.
  const drawn = () => page.waitForFunction(() => {
    const canvas = document.querySelector('.drive-road__overlay');
    const { data } = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height);
    return Number(canvas.dataset.shapes) >= 7 && data.some(value => value);
  });
  const visible = () => speed.filter({ hasText: /^45$/ }).waitFor();
  const hidden = async () => {
    await speed.waitFor({ state: 'hidden' });
    assert.equal(await page.locator('.drive-road__overlay').evaluate(canvas =>
      canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height).data.some(value => value)), false);
  };
  await page.exposeFunction('mapFrame', rtp => sender.evaluate(timestamp => {
    const packet = new DataView(new ArrayBuffer(12));
    packet.setUint32(0, 0x43564631);
    packet.setUint32(4, 42);
    packet.setUint32(8, timestamp);
    channel.send(packet.buffer);
  }, rtp));
  await video.evaluate(el => {
    function map(_, metadata) {
      window.mapFrame(metadata.rtpTimestamp);
      window.mapping = el.requestVideoFrameCallback(map);
    }
    window.mapping = el.requestVideoFrameCallback(map);
  });
  await publishing('live', async () => {
    await visible();
    await drawn();
  });
  await publishing('uncalibrated', hidden);
  await publishing('live', async () => {
    await visible();
    await video.evaluate(el => el.cancelVideoFrameCallback(window.mapping));
    await hidden();
  });
}

async function exercise(page, sender, base, takeovers, publishing) {
  const responses = [];
  page.on('response', response => {
    if (response.url() === base + '/api/v1/drive/stream') responses.push([response.request().method(), response.status()]);
  });
  const start = page.locator('.drive-road__start');
  const video = page.locator('video.drive-road__video');
  const expanded = page.locator('.drive-workspace[data-fullscreen=true]');
  const released = () => sender.waitForFunction(() => window.channel.readyState === 'closed');
  async function playing() {
    await video.waitFor();
    const time = await video.evaluate(el => el.currentTime);
    await page.waitForFunction(since => {
      const el = document.querySelector('video.drive-road__video');
      return el?.videoWidth > 0 && !el.paused && el.currentTime > since + 0.1;
    }, time);
    await sender.waitForFunction(() => window.channel?.readyState === 'open');
    assert.deepEqual(await sender.evaluate(() => [channel.label, channel.ordered, channel.maxRetransmits]), ['data', false, 0]);
    return video.evaluate(el => el.srcObject.getVideoTracks()[0].id);
  }

  await page.goto(base + '/drive');
  await start.waitFor();
  assert.deepEqual(takeovers, []);
  await start.click();
  const takeover = page.locator('.drive-road__takeover');
  await takeover.waitFor();
  assert.deepEqual(takeovers, [false]);
  await takeover.click();
  const track = await playing();
  await verifyHud(page, sender, video, publishing);
  // Observe actual decoded frames and the isolated road topic without renegotiating video.
  await publishing('live', async () => {
    const t = cameraLabels[await page.locator('html').getAttribute('lang')];
    await page.locator('.drive-road__controls .drive-camera__open').click();
    const dialog = page.getByRole('dialog', { name: t.title });
    await dialog.getByRole('button', { name: t.start, exact: true }).click();
    await dialog.locator('[data-camera-phase=running][data-camera-signal=fresh][data-camera-signaling=true]').waitFor();
    await dialog.getByRole('button', { name: t.create, exact: true }).click();
    const snapshot = JSON.parse(await dialog.locator('.drive-camera__preview').textContent());
    assert.equal(snapshot.status.camera, 'fresh');
    const dimensions = await video.evaluate(el => [el.videoWidth, el.videoHeight]);
    assert.deepEqual([snapshot.browser.width, snapshot.browser.height], dimensions);
    assert.equal(await dialog.getByRole('button', { name: t.send }).count(), 0);
    await dialog.getByRole('button', { name: t.stop, exact: true }).click();
    await dialog.locator('[data-camera-phase=stopped]').waitFor();
    await page.keyboard.press('Escape');
    await dialog.waitFor({ state: 'hidden' });
  });
  assert.equal(await playing(), track);
  await page.locator('.drive-fullscreen-toggle').press('Enter');
  await expanded.waitFor();
  assert.equal(await playing(), track);
  await page.keyboard.press('Escape');
  await expanded.waitFor({ state: 'hidden' });
  assert.equal(await playing(), track);
  assert.deepEqual(takeovers, [false, true]);
  await page.locator('.drive-road__stop').click();
  await start.waitFor();
  await released();
  await start.click();
  assert.notEqual(await playing(), track);
  await page.locator('nav a[href="/logs"]:visible').click();
  await page.waitForURL(base + '/logs');
  await released();
  assert.deepEqual(takeovers, [false, true, false, false]);
  assert.deepEqual(responses, [['POST', 409], ['POST', 200], ['POST', 503], ['POST', 200]]);
}

export async function startRoad() {
  const takeovers = [];
  let sender;
  const server = createServer(async (req, res) => {
    res.setHeader('Content-Type', 'application/json');
    try {
      assert.equal(req.method + ' ' + req.url, 'POST /stream');
      const offer = await json(req);
      assert.deepEqual(offer.cameras, ['road']);
      assert.deepEqual(offer.bridge_services_in, []);
      assert.deepEqual(offer.bridge_services_out, []);
      assert.equal(offer.carrot_state, true);
      takeovers.push(offer.takeover);
      if (takeovers.length === 1) {
        res.writeHead(409).end(JSON.stringify({ ok: false, code: 'carrot_vision_busy' }));
        return;
      }
      // The daemon is briefly unavailable on restart. Retry without takeover.
      if (takeovers.length === 3) {
        res.writeHead(503).end('{}');
        return;
      }
      // Simulate a peer spending five seconds in ICE gathering.
      if (offer.takeover) await delay(5100);
      res.end(JSON.stringify(await sender.evaluate(answer, offer.sdp)));
    } catch (error) {
      console.error(error);
      res.writeHead(500).end();
    }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');
  return {
    port: server.address().port,
    close: () => server.close(),
    async verify(browser, base, publishing) {
      const context = await browser.newContext();
      try {
        context.setDefaultTimeout(15000);
        const errors = [];
        context.on('page', page => page.on('pageerror', error => errors.push(error.message)));
        sender = await context.newPage();
        await exercise(await context.newPage(), sender, base, takeovers, publishing);
        assert.deepEqual(errors, []);
        console.log('Host browser passed: WebRTC takeover, playback, CVF1 + native HUD and road overlay, fullscreen, stop, restart and leave');
      } finally {
        await context.close();
      }
    },
  };
}
