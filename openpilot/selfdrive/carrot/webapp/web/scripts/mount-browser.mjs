import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { setTimeout as delay } from 'node:timers/promises';
import { labels } from '../apps/web/src/device/mount/labels.ts';

const radians = degrees => degrees * Math.PI / 180;

/** Feeds the page with a device that leans as `pose` says, ten times a second. */
export async function streamMount(page, base, car) {
  const caps = await (await page.request.get(base + '/api/v1/capabilities')).json();
  await page.route('**/api/v1/capabilities', route => route.fulfill({
    json: { ...caps, supported_features: ['capabilities', 'stream', 'get_stock_settings'] },
  }));
  await page.route('**/api/v1/device/settings', route => route.fulfill({
    json: { identity: {}, software: {}, controls: [], guide_pages: 0, calibration: car.saved ?? null },
  }));
  const open = new Set();
  let ticks = 1000;
  function states() {
    const ms = ++ticks * 100;
    const state = (topic, ttl_ms, payload) => ({ topic, source_monotonic_time: ms + '000000', received_monotonic_ms: ms,
      age_ms: 0, ttl_ms, valid: true, stale: false, payload });
    const [p, r] = [radians(car.pitch), radians(car.roll)];
    return [
      state('deviceState', 5000, { memoryUsagePercent: 40, freeSpacePercent: 50, cpuTempC: [50], deviceType: car.device, started: car.started }),
      ...car.started && car.device !== 'pc' ? [
        state('carState', 1000, { vEgo: car.speed }),
        state('roadCameraState', 1000, { frameId: ticks, timestampSof: String(ms), timestampEof: String(ms + 1), sensor: 'ox03c10' }),
        ...car.learned !== null ? [state('liveCalibration', 2500, { calibrated: !!car.learned, rpyCalib: [0, ...(car.learned ?? [0, 0]).map(radians)] })] : [],
        state('accelerometer', 1000, { shake: 0.2, acceleration:
          [-9.81 * Math.sin(p), -9.81 * Math.cos(p) * Math.sin(r), -9.81 * Math.cos(p) * Math.cos(r)] }),
      ] : [],
    ];
  }
  await page.routeWebSocket(url => url.pathname === '/api/v1/stream', socket => {
    const topics = new URL(socket.url()).searchParams.get('topics').split(',');
    const stream_epoch = 'mount-' + ticks;
    let seq = 0;
    const send = frame => socket.send(JSON.stringify({ stream_epoch, ...frame }));
    const mine = () => states().filter(state => topics.includes(state.topic));
    send({ kind: 'hello', protocol_version: caps.protocol_version, server_build_id: caps.server_build_id, supported_features: topics });
    send({ kind: 'snapshot', seq, cursor: 0, jobs: topics.includes('jobs') ? { jobs: [] } : null, states: mine() });
    const timer = setInterval(() => send({ kind: 'state', seq: ++seq, states: mine() }), 100);
    open.add(timer);
    socket.onClose(() => clearInterval(timer));
  });
  return () => open.forEach(clearInterval);
}

export async function checkMount(context, base, inspect, axe) {
  const page = await context.newPage();
  page.setDefaultTimeout(8000);
  await page.addInitScript({ path: axe });
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  const car = { device: 'tici', started: true, speed: 0, pitch: 12, roll: 5, learned: undefined };
  const stop = await streamMount(page, base, car);
  try {
    await page.goto(base + '/system/diagnostics');
    await page.locator('main a[href="/system/diagnostics/mount"]').click();
    await page.waitForURL(base + '/system/diagnostics/mount');
    const t = labels[await page.locator('html').getAttribute('lang')];
    const note = name => page.locator('.mount-page[data-note="' + name + '"]').waitFor();
    const meta = text => page.locator('.detail-header__meta').getByText(text, { exact: true }).waitFor();
    const axis = (name, level) => page.locator('.mount-readings [data-axis="' + name + '"][data-level="' + level + '"]').waitFor();
    const words = (name, text) => page.locator('.mount-readings [data-axis="' + name + '"]').getByText(text, { exact: true }).waitFor();
    await note('parked');
    await page.reload(); // The server knows this address too.
    await page.locator('.mount-stage[data-ready]').waitFor();
    await note('parked');
    await meta(t.bad);
    await words('pitch', t.now(t.Down, '12.0') + ', ' + t.turn(t.Up, '7.1'));
    await words('roll', t.now(t.Cw, '5.0') + ', ' + t.turn(t.Ccw, '5.0'));
    await axis('yaw', 'unknown');
    // A real device moves the picture itself. The sample control stays away.
    assert.equal(await page.locator('.mount-pad').count(), 0);
    Object.assign(car, { pitch: 4.9, roll: 0 });
    await meta(t.good);
    await words('pitch', t.now(t.Down, '4.9') + ', ' + t.fits);
    assert.equal(await page.locator('.mount-tag:visible').count(), 0);
    await inspect(page);
    const { innerWidth: width } = await page.evaluate(() => ({ innerWidth }));
    const layout = await page.evaluate(() => {
      const box = name => document.querySelector(name).getBoundingClientRect();
      const [stage, side] = [box('.mount-stage'), box('.mount-readings')];
      return { wide: document.documentElement.scrollWidth > innerWidth, height: stage.height,
        overlap: side.bottom > stage.top && side.right > stage.left && side.left < stage.right };
    });
    assert.deepEqual([layout.wide, layout.overlap, layout.height >= 200], [false, false, true], JSON.stringify(layout));
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'mount-' + width + '.png') });

    // The road gives left and right as well.
    Object.assign(car, { speed: 15, learned: [4.5, 5] });
    await note('live');
    await axis('yaw', 'bad');
    await words('yaw', t.now(t.Left, '5.0') + ', ' + t.turn(t.Right, '5.0'));
    // Right after the ignition only the saved calibration is there. It matches the device's own screen.
    Object.assign(car, { speed: 0, pitch: -1.8, learned: null, saved: { status: 'calibrated', pitch: -1.5, yaw: 0 } });
    await page.reload();
    await note('live');
    await words('pitch', t.now(t.Up, '1.5') + ', ' + t.fits);
    await words('yaw', t.now(undefined, '0.0') + ', ' + t.fits);
    assert.equal(await page.locator('.mount-readings [data-axis="yaw"] .mount-icon').count(), 0);
    await meta(t.good);
    car.started = false;
    await note('off');
    await meta(t.unknown);
    // Only a computer without a sensor shows the sample that can be moved by hand.
    Object.assign(car, { device: 'pc', started: true });
    const pad = page.locator('.mount-pad');
    await pad.focus();
    for (let i = 0; i < 15; i++) await page.keyboard.press('ArrowUp');
    await words('pitch', t.now(t.Down, '4.9') + ', ' + t.fits);
    await axis('roll', 'bad');
    await inspect(page);
    await page.locator('main .cw-page-back').click();
    await page.waitForURL(base + '/system/diagnostics');
    await delay(50);
    assert.deepEqual(errors, []);
  } finally {
    stop();
    await page.close();
  }
}
