import assert from 'node:assert/strict';
import { resolve } from 'node:path';

const views = ['live', 'cells', 'ecu', 'standard', 'faults', 'modules', 'link'];
const rows = [{ did: '0101', hex: 'A1B2C3D4', age: 0.5 }, { did: '0102', hex: '', age: null }];

function snapshot(ice) {
  const mode01 = ice ? '7E0' : '7E3';
  return {
    address: '02:11:22:33:44:55', onroad: true, running: true, connected: true,
    profile: ice ? 'ice' : 'ev', state: 'polling', dongle: 'Test adapter', last_error: '', qps: 1.9,
    values: ice ? { engineRpm: 780, coolantTemp: 83 } : { socBms: 76.5, packVoltage: 752.1, packCurrent: -1.3 },
    cells: ice ? [] : [3.92, null, 3.93, 3.94, 3.91, 3.92], temperatures: ice ? [] : [24, null],
    deterioration: ice ? [] : [98.4, null], tires: [{ psi: 35, temperature: 21 }],
    ecus: [{ ecu: '7E4', name: 'BMS', dids: rows.map(row => row.did) },
      { ecu: mode01, name: ice ? 'ECM' : 'MCU', dids: [] }],
    ident: ['F187', 'F189'], quick_ident: ['F187'], mode01, watching: '', rows: [],
  };
}

export async function checkObd(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const ice = width === 844;
  const live = snapshot(ice);
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/obd';
  const endpoint = api + '**';
  let supported = false, owner, gets = 0;
  let status = { ...live, connected: false, running: false, state: '', profile: '', values: {},
    cells: [], temperatures: [], deterioration: [], tires: [], qps: null };
  const watches = [], reads = [], expected = [];
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features = supported ? ['capabilities', 'obd_status', 'watch_obd_ecu', 'request_obd_read'] : ['capabilities'];
    return route.fulfill({ json: data });
  };
  const respond = route => {
    const request = route.request();
    if (request.method() === 'GET') {
      assert.equal(request.url(), api, 'ordinary status must not select a watch');
      gets++;
      return route.fulfill({ json: status });
    }
    assert.equal(request.method(), 'POST');
    const body = request.postDataJSON();
    if (request.url() === api + '/watch') {
      owner ??= body.owner;
      assert.match(owner, /^[a-f0-9]{32}$/);
      assert.deepEqual(body, { ecu: body.ecu, owner });
      assert.ok(body.ecu === '7E4' || body.ecu === '');
      // Repeated heartbeats for the same ECU renew the current watch.
      if (!body.ecu || watches.at(-1) !== body.ecu) watches.push(body.ecu);
      return route.fulfill({ json: { ...status, watching: body.ecu, rows: body.ecu ? rows : [] } });
    }
    assert.equal(request.url(), api + '/request');
    assert.deepEqual(body, expected[reads.length], 'only explicitly requested diagnostic reads are allowed');
    reads.push(body);
    if (ice && reads.length === 1) return route.fulfill({ status: 504 });
    const hex = { '0100': '00180000', '010C': '0C80', '010D': '2A', '1902FF': 'FF01230001',
      '22F187': '45434D313233', '22F189': '312E30' }[body.req];
    const error = body.req === '1902FF' && body.ecu === live.mode01 ? 'no_data' : '';
    return route.fulfill({ json: { ok: !error, hex: error ? '' : hex, error } });
  };

  const panel = page.locator('.obd-page');
  const field = key => panel.locator('.obd-values [data-key="' + key + '"] dd');
  const select = async view => {
    const picker = panel.locator('[data-obd=view]').getByRole('combobox');
    await picker.click();
    await panel.locator('[role=listbox][data-open=true]').getByRole('option').nth(views.indexOf(view)).click();
    assert.equal(await picker.getAttribute('data-value'), view);
  };
  const inspect = async view => {
    await checkAccessibility();
    assert.ok(await panel.evaluate(el => [document.documentElement, el, ...el.querySelectorAll('.obd-values, [data-obd=results]')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), view + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, 'obd-' + view + '-' + width + '.png'), animations: 'disabled',
    });
  };
  const read = panel.locator('.obd-read');
  const results = panel.locator('[data-obd=results]');
  const run = async (steps, text) => {
    assert.deepEqual(reads, expected);
    expected.push(...steps);
    await read.click();
    await results.filter({ hasText: text }).waitFor();
    await panel.locator('[data-obd=progress]').waitFor({ state: 'hidden' });
    assert.deepEqual(reads, expected);
  };
  const release = async action => {
    await Promise.all([
      page.waitForResponse(r => r.url() === api + '/watch' && r.request().postDataJSON().ecu === ''),
      action(),
    ]);
  };

  await page.route(capabilities, features);
  await page.route(endpoint, respond);
  try {
    await page.goto(base + '/system/diagnostics/obd');
    await page.locator('[data-obd=unsupported]').waitFor();
    assert.equal(gets, 0);
    supported = true;
    if (width === 320) status.address = '';
    if (ice) Object.assign(status, { running: true, state: 'waiting' });
    await page.reload();
    const reason = width === 320 ? 'unselected' : ice ? 'disconnected' : 'stale';
    await panel.locator('[data-obd=' + reason + ']').waitFor();
    assert.equal(await panel.locator('.obd-read:enabled').count(), 0);
    await select('link');
    assert.equal(await field('address').innerText(), status.address || '—');
    assert.deepEqual(watches, []);
    status = live;
    await page.reload();
    await field(ice ? 'engineRpm' : 'packVoltage').filter({ hasText: ice ? '780' : '752.1' }).waitFor();
    assert.equal(await panel.getAttribute('data-profile'), live.profile);
    await inspect(live.profile);
    if (!ice) {
      await select('cells');
      assert.match(await field('cell1').innerText(), /3\.92/);
      assert.equal(await field('cell2').innerText(), '—');
      await Promise.all([
        inspect('cells'),
        width === 320 && page.waitForResponse(r => r.url() === api && r.request().method() === 'GET'),
      ]);
    }
    assert.deepEqual(watches, []);
    assert.deepEqual(reads, []);

    if (!ice && width !== 1280) {
      await select('ecu');
      await panel.filter({ hasText: 'A1B2C3D4' }).waitFor();
      await release(() => select('standard'));
      assert.deepEqual(watches, ['7E4', '']);
    } else await select('standard');
    const standard = ['0100', '010C', '010D'].map(req => ({ ecu: live.mode01, req }));
    if (ice) {
      expected.push(standard[0]);
      await read.click();
      await panel.locator('[data-obd=error]').waitFor();
      assert.deepEqual(reads, expected, 'timeout must stop the sequence');
    }
    await run(standard, /800 rpm/);
    assert.equal(await results.locator('[data-req="010D"] dd').innerText(), '42 km/h');
    await inspect('standard');
    await read.click();
    await results.waitFor({ state: 'hidden' });

    await select('faults');
    await run(live.ecus.map(({ ecu }) => ({ ecu, req: '1902FF' })), /P0123/);
    assert.match(await results.locator('[data-ecu="' + live.mode01 + '"] dd').innerText(), /^(응답 없음|No response|无响应)$/);
    // Only an ECU with codes can be cleared, after a question, and its codes are read again.
    assert.equal(await panel.locator('.obd-clear').count(), 1);
    const cleared = [];
    const clear = route => {
      cleared.push(route.request().postDataJSON());
      return width === 1280 ? route.fulfill({ status: 409, body: 'refused' })
        : route.fulfill({ json: { ok: true, response: '54', raw: '54', backup: '/backup.json', before: [] } });
    };
    await page.route(base + '/api/obd/clear', clear);
    await results.locator('[data-ecu="7E4"] .obd-clear').click();
    await inspect('clear');
    assert.deepEqual(cleared, []);
    if (width !== 1280) expected.push({ ecu: '7E4', req: '1902FF' });
    await page.locator('dialog.obd-confirm-clear .cw-btn--danger').click();
    await results.locator('.obd-note').filter({ hasText: width === 1280 ? /P/ : '/backup.json' }).waitFor();
    await results.locator('.obd-clear:enabled').waitFor();
    assert.deepEqual(cleared, [{ ecu: '7E4' }]);
    assert.deepEqual(reads, expected);
    await page.unroute(base + '/api/obd/clear', clear);
    await select('modules');
    if (width === 1280) await panel.locator('.obd-full').getByRole('switch').click();
    const ids = width === 1280 ? live.ident : live.quick_ident;
    await run(live.ecus.flatMap(({ ecu }) => ids.map(did => ({ ecu, req: '22' + did }))), /ECM123/);

    if (width === 1280) {
      await select('ecu');
      await panel.filter({ hasText: 'A1B2C3D4' }).waitFor();
      await inspect('ecu');
      await release(() => select('live'));
      const pause = panel.locator('.obd-pause');
      await pause.click();
      const paused = gets;
      await page.waitForTimeout(1300);
      assert.equal(gets, paused, 'a paused view must not keep reading');
      await Promise.all([page.waitForResponse(r => r.url() === api && r.request().method() === 'GET'), pause.click()]);
      await Promise.all([page.waitForResponse(api + '/watch'), select('ecu')]);
      assert.deepEqual(watches, ['7E4', '', '7E4']);
      await release(() => panel.locator('a[href="/system/diagnostics/bluetooth"]').click());
      await page.waitForURL(base + '/system/diagnostics/bluetooth');
    } else {
      await page.locator('main .cw-page-back[href="/system/diagnostics"]').click();
      await page.waitForURL(base + '/system/diagnostics');
    }
    assert.deepEqual(watches, width === 1280 ? ['7E4', '', '7E4', ''] : ice ? [] : ['7E4', '']);
    assert.deepEqual(reads, expected);
  } finally {
    await page.unroute(endpoint, respond);
    await page.unroute(capabilities, features);
  }
}
