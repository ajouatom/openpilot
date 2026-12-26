// Short network drops must not blank a live route, and an old route must not outlive its three seconds.
// Real sockets, H.264 and the native publisher are covered by navi-browser.mjs.
import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { driveLayoutCopy } from '../apps/web/src/shared/lib/drive-copy/index.ts';

const png = Buffer.from('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mNk+A8AAQUBAScY42YAAAAASUVORK5CYII=', 'base64');

function overlay(sequence) {
  const header = Buffer.from(JSON.stringify({
    type: 'carrotNaviMedia', kind: 'image', name: 'tbt_current_compact', messageType: 1, formatOrReason: 1,
    version: 1, sessionId: 'route', sequence, present: true,
  }));
  const size = Buffer.alloc(4);
  size.writeUInt32BE(header.length);
  return Buffer.concat([Buffer.from('CNWB\x01', 'latin1'), size, header, png]);
}

const meta = { present: true };
const guidance = JSON.stringify({
  version: 1, type: 'carrotNaviState', ageMs: 0,
  state: {
    connected: true, sessionId: 'route',
    guidanceCurrent: { meta, mainText: 'Turn left', roadName: '', distanceM: 300 },
    route: { meta, remainingDistanceM: 12_400, remainingTimeSec: 1380 },
    navigationStatus: { meta, guidanceActive: true, offRoute: false },
  },
});

export async function checkNaviReconnect(page, base, checkAccessibility) {
  const capabilities = base + '/api/v1/capabilities';
  const destination = base + '/api/v1/navigation/destination';
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features.push('navi_state', 'navi_media', 'read_destination');
    return route.fulfill({ json: data });
  };
  const links = { state: [], media: [] };
  let up = true;
  let feeding = true;
  await page.route(capabilities, features);
  await page.route(destination, route => route.fulfill({ json: {
    destination: null, distance_m: null, has_waypoints: false, invalid_destination: false, key_configured: true, revision: '0000000000000001',
  } }));
  await page.routeWebSocket(/\/api\/v1\/navi\/(state|media)\?/, ws => {
    const channel = new URL(ws.url()).pathname.endsWith('state') ? 'state' : 'media';
    if (!up) return ws.close({ code: 1011 });
    links[channel].push(ws);
    // The producer sends every current image again to a new subscriber, with the same number.
    if (channel === 'media') ws.send(overlay(7));
    else ws.send(JSON.stringify({ version: 1, type: 'carrotNaviSession', status: 'accepted' }));
  });
  const feed = setInterval(() => {
    if (feeding && up) try { links.state.at(-1)?.send(guidance); } catch { /* closing */ }
  }, 200);
  const instruction = page.locator('.drive-navi__instruction').filter({ hasText: 'Turn left' });
  const arrow = page.locator('img[data-overlay=tbt_current_compact]');
  // Counts every moment the route or its arrow leaves the page.
  const watch = () => page.evaluate(() => {
    window.blanked = 0;
    window.watcher?.disconnect();
    window.watcher = new MutationObserver(() => {
      if (!document.querySelector('.drive-navi__instruction') || !document.querySelector('img[data-overlay]')) window.blanked++;
    });
    window.watcher.observe(document.querySelector('.drive-workspace'), { subtree: true, childList: true });
  });
  const blanked = () => page.evaluate(() => window.blanked);
  try {
    await page.goto(base + '/drive');
    if (!await page.locator('.drive-navi').count()) {
      // This orientation starts with one area. Navigation is in the other.
      const handle = page.locator('.drive-dock-wrap[data-collapsed=true] .drive-dock-handle');
      if (await handle.isVisible()) await handle.click();
      await page.locator('.drive-dock__btn--layout').click();
      const layout = page.locator('.drive-layout-dialog[open]');
      const { driveLayoutModeSplit: split } = driveLayoutCopy[await page.locator('html').getAttribute('lang')];
      await layout.getByRole('button', { name: split, exact: true }).click();
      await page.keyboard.press('Escape');
      await layout.waitFor({ state: 'hidden' });
    }
    await instruction.waitFor();
    await arrow.waitFor();
    await page.locator('.drive-navi .drive-pane__eyebrow').waitFor();
    await checkAccessibility();
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'navi-guidance-' + page.viewportSize().width + '.png'),
    });
    await watch();
    const reopened = async (channel, count) => {
      const deadline = Date.now() + 4000;
      while (links[channel].length < count && Date.now() < deadline) await page.waitForTimeout(50);
      assert.equal(links[channel].length, count, channel);
    };
    // Media only: one new media socket, the same state socket.
    await links.media[0].close({ code: 1011 });
    await reopened('media', 2);
    assert.equal(links.state.length, 1);
    // State: both start again as one viewer.
    await links.state[0].close({ code: 1011 });
    await reopened('state', 2);
    await reopened('media', 3);
    await page.waitForTimeout(3500); // Past the hold, so an unconfirmed arrow would be gone.
    await instruction.waitFor();
    await arrow.waitFor();
    assert.equal(await blanked(), 0, 'short drops keep the last route on screen');
    // The popup opens from the card and returns focus to it.
    const search = page.locator('.drive-navi__search');
    await search.click();
    await page.getByRole('dialog').waitFor();
    await page.keyboard.press('Escape');
    await page.locator('.drive-navi__search:focus').waitFor();
    // A longer loss: the route leaves at its own expiry and comes back without a tap.
    up = false;
    await links.state.at(-1).close({ code: 1011 });
    await instruction.waitFor({ state: 'detached', timeout: 4500 });
    assert.equal(await arrow.count(), 0);
    await page.locator('.drive-navi__takeover').waitFor({ timeout: 12_000 });
    up = true;
    await instruction.waitFor({ timeout: 13_000 });
    await arrow.waitFor();
    feeding = false;
    await instruction.waitFor({ state: 'detached', timeout: 4500 });
  } finally {
    clearInterval(feed);
    await page.unroute(capabilities, features);
    await page.unroute(destination);
    await page.goto(base + '/settings');
  }
}
