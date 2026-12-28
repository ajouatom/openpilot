import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/shift/labels.ts';

const SOUNDS = [
  { id: 1, ko: '4기통 터보', en: 'Turbo four', zh: '四缸涡轮' }, { id: 2, ko: 'V6', en: 'V6', zh: 'V6' },
  { id: 3, ko: 'V8', en: 'V8', zh: 'V8' }, { id: 4, ko: 'V10', en: 'V10', zh: 'V10' },
  { id: 5, ko: '로터리', en: 'Rotary', zh: '转子' }, { id: 6, ko: '전자음', en: 'Electric', zh: '电子音' },
];
const AVANTE = { ratios: [3.714, 2.261, 2.174, 1.621, 0.927, 0.767, 0.878, 0.698], finals: [3.8, 2.714], standard: true };
const CAR = { address: 'AA:BB:CC:DD:EE:FF', name: 'IONIQ 5', state: 'connected', error: '' };
const NO_CAR = { address: '', name: '', state: 'none', error: '' };

/** The virtual gear shift page against a pretended device: what is asked, and what a refusal leaves on the page. */
export async function checkShift(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const state = {
    enabled: false, sound: 1, output: 0, range: 1, feel: 1, preview: 0, stationary: true,
    tone: { pops: 20, low: 60, rough: 50 }, gears: AVANTE, sounds: SOUNDS, car: NO_CAR,
  };
  const asked = [], sockets = [];
  let refusal, down = false;
  const last = () => asked.at(-1);
  const respond = async route => {
    const request = route.request();
    if (down) return route.fulfill({ status: 503, json: { ok: false, error: 'legacy_unavailable' } });
    if (request.method() === 'GET') return route.fulfill({ json: state });
    const body = request.postDataJSON();
    asked.push([new URL(request.url()).pathname, body]);
    if (refusal) return route.fulfill(refusal);
    const operation = asked.at(-1)[0].split('/').at(-1);
    if (operation === 'tone') state.tone = body;
    else if (operation === 'preview') state.preview = body.sound;
    else if (operation === 'stop') state.preview = 0;
    else if (operation === 'car-forget') Object.assign(state, { car: NO_CAR, output: 0 });
    else if (operation !== 'gears') Object.assign(state, body);
    return route.fulfill({ json: { ok: true } });
  };
  await page.route('**/api/virtual-shift**', respond);
  await page.route('**/api/bluetooth/car-forget', respond);
  await page.routeWebSocket('**/ws/engine_sound', socket => {
    sockets.push(socket);
    const timer = setInterval(() => socket.send(Buffer.alloc(960)), 10);
    socket.onClose(() => clearInterval(timer));
  });

  const view = page.locator('.shift-page');
  const part = name => view.locator(`[data-shift=${name}]`);
  const radio = (name, value) => part(name).locator(`input[type=radio][value="${value}"]`);
  const toast = view.locator('.cw-toast[data-open=true]');
  const answered = action => Promise.all([
    page.waitForResponse(r => r.url().includes('/api/') && r.request().method() === 'POST'), action(),
  ]);
  const checked = async (name, value) => {
    await view.locator(`[data-shift=${name}] input[type=radio][value="${value}"]:checked`).waitFor({ state: 'attached' });
    assert.equal(await part(name).locator('input[type=radio]:checked').count(), 1);
  };
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await view.evaluate(el => [document.documentElement, el, ...el.querySelectorAll('.bt-panel')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'shift-' + name + '-' + width + '.png'), animations: 'disabled', fullPage: true,
    });
  };

  try {
    await page.goto(base + '/system/diagnostics/shift');
    await part('gears').waitFor();
    const t = labels[await page.locator('html').getAttribute('lang')];
    await inspect('open');
    assert.equal(sockets.length, 0, 'nobody asked this page to play');

    // Every choice is one request, and the page shows what is stored.
    await answered(() => part('switch').getByRole('switch').click());
    assert.deepEqual(last(), ['/api/virtual-shift/enable', { enabled: true }]);
    await part('switch').locator('[aria-checked=true]').waitFor();
    for (const [name, value] of [['feel', 3], ['range', 2], ['sound', 5], ['sound', 0]]) {
      await answered(() => radio(name, value).click());
      assert.deepEqual(last(), ['/api/virtual-shift/' + name, { [name]: value }]);
      await checked(name, value);
    }
    // Two quick touches are two requests. Neither is lost and neither mark is left alone.
    const before = asked.length;
    await page.evaluate(() => {
      document.querySelector('[data-shift=feel] input[value="2"]').click();
      document.querySelector('[data-shift=range] input[value="0"]').click();
    });
    while (asked.length < before + 2) await page.waitForResponse(r => r.request().method() === 'POST');
    await checked('feel', 2);
    await checked('range', 0);
    // Each slider keeps the other two.
    await part('sound').locator('input[type=range]').nth(1).focus();
    await answered(() => page.keyboard.press('ArrowRight'));
    assert.deepEqual(last(), ['/api/virtual-shift/tone', { pops: 20, low: 65, rough: 50 }]);

    // Listening is not choosing. A playing sound can be stopped while driving.
    const listen = part('sound').getByRole('button');
    await answered(() => listen.nth(1).click());
    assert.deepEqual(last(), ['/api/virtual-shift/preview', { sound: 2 }]);
    await listen.nth(1).filter({ hasText: t.stop }).waitFor();
    await checked('sound', 0);
    state.stationary = false;
    await view.getByText(t.parked).waitFor();
    assert.deepEqual([await listen.nth(0).isEnabled(), await listen.nth(1).isEnabled()], [false, true]);
    await answered(() => listen.nth(1).click());
    assert.deepEqual(last(), ['/api/virtual-shift/stop', {}]);
    state.stationary = true;

    // A refusal says why and shows the stored value again.
    refusal = { status: 409, json: { ok: false, error: 'setup requires fresh stationary and disengaged state' } };
    await answered(() => radio('feel', 1).click());
    await toast.filter({ hasText: t.refused }).waitFor();
    await checked('feel', 2);
    // What is typed stays when it is not taken.
    refusal = { status: 400, body: 'invalid gears' };
    const field = part('gears').locator('input');
    await field.nth(7).fill('');
    await field.nth(0).fill('3,9');
    await page.waitForResponse(r => r.request().method() === 'GET' && r.url().endsWith('/api/virtual-shift'));
    await answered(() => part('gears').getByRole('button').first().click());
    assert.deepEqual(last(), ['/api/virtual-shift/gears', { gears: '3.9,2.261,2.174,1.621,0.927,0.767,0.878,0,3.8,2.714' }]);
    await toast.filter({ hasText: t.gearsBad }).waitFor();
    assert.deepEqual([await field.nth(0).inputValue(), await field.nth(7).inputValue()], ['3,9', '']);
    refusal = undefined;
    await answered(() => part('gears').getByRole('button').last().click());
    assert.deepEqual(last(), ['/api/virtual-shift/gears', { gears: '' }]);
    await page.waitForFunction(() => document.querySelector('[data-shift=gears] input').value === '3.714');

    // The car speaker without a car leads to the connection instead of being chosen.
    const count = asked.length;
    await radio('output', 1).click();
    await toast.filter({ hasText: t.pickFirst }).waitFor();
    await checked('output', 0);
    assert.equal(asked.length, count);
    assert.equal(await part('car').locator('a:focus').getAttribute('href'), '/system/diagnostics/bluetooth?mode=car');
    state.car = { ...CAR, state: 'waiting', error: 'silent br-connection-page-timeout' };
    await part('car').getByText(`IONIQ 5 · ${t.offline} · ${t.errors.silent} (br-connection-page-timeout)`).waitFor();
    state.car = CAR;
    await answered(() => radio('output', 1).click());
    await checked('output', 1);
    await answered(() => part('car').getByRole('button').click());
    assert.deepEqual(last(), ['/api/bluetooth/car-forget', {}]);
    await checked('output', 0);

    // The phone plays on every page, connects again, and is silent with another output.
    await answered(() => radio('output', 2).click());
    await part('output').getByRole('status').filter({ hasText: t.phoneHow }).waitFor();
    assert.equal(sockets.length, 1);
    await inspect('phone');
    await page.locator('a[data-route-back]').click();
    await page.waitForURL(base + '/system/diagnostics');
    await sockets[0].close();
    while (sockets.length < 2) await page.waitForTimeout(100);
    await page.locator('main a[href="/system/diagnostics/shift"]').click();
    await part('output').getByRole('status').filter({ hasText: t.phoneHow }).waitFor();
    // A reload plays on, from the first touch.
    await page.reload();
    await part('output').getByRole('status').filter({ hasText: t.phoneTouch }).waitFor();
    assert.equal(sockets.length, 3);
    await part('switch').locator('h2').click();
    await part('output').getByRole('status').filter({ hasText: t.phoneHow }).waitFor();
    await answered(() => radio('output', 0).click());
    assert.equal(await page.evaluate(() => localStorage.getItem('carrot.engineSound.page.v1')), null);
    state.output = 2; // picked on another phone
    await part('output').getByRole('button').waitFor();
    await part('output').getByText(t.phoneOther).waitFor();

    // The device goes away and comes back. Nothing has to be pressed.
    down = true;
    await view.getByRole('alert').filter({ hasText: t.off }).waitFor();
    down = false;
    await view.getByRole('alert').waitFor({ state: 'hidden' });
  } finally {
    await page.evaluate(() => localStorage.removeItem('carrot.engineSound.page.v1')).catch(() => {});
    await page.unroute('**/api/virtual-shift**', respond);
    await page.unroute('**/api/bluetooth/car-forget', respond);
  }
}
