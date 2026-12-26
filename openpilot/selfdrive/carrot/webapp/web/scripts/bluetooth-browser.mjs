import assert from 'node:assert/strict';
import { resolve } from 'node:path';

const address = '02:11:22:33:44:55';
const name = 'HID Test Remote';
const nearby = { address, name, paired: false, connected: false, battery: null, config: null };
const paired = {
  ...nearby, paired: true,
  config: { name, profile: 'generic', enabled: false, gestures: { double: true, long: false }, mapping: { 'key:30': 'none' } },
};
const connected = { ...paired, connected: true, battery: 87 };
const token = 'key:115@double';

const bluetoothText = { ko: '왼쪽 방향지시등 켜짐', en: 'Left indicator on', 'zh-Hans': '左转向灯亮起' };

export async function checkBluetooth(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/bluetooth';
  const status = {
    obd_address: '', enabled: false, available: false, discovering: false, devices: [],
    pairing: null, prompt: null, failed: null, learning: null, button: null,
  };
  let supported = false, reads = 0, next;
  const writes = [], expected = [];
  const features = async route => {
    const data = await (await route.fetch()).json();
    data.supported_features = supported ? ['capabilities', 'bluetooth_status', 'change_bluetooth'] : ['capabilities'];
    return route.fulfill({ json: data });
  };
  const respond = route => {
    const request = route.request();
    if (request.method() === 'GET') reads++;
    else {
      assert.equal(request.method(), 'POST');
      writes.push(request.postDataJSON());
      Object.assign(status, next);
      next = undefined;
    }
    return route.fulfill({ json: status });
  };
  // Apply the next snapshot only on POST. A poll cannot satisfy a user action.
  const change = async (button, body, patch, key) => {
    expected.push(body);
    next = patch;
    await Promise.all([
      page.waitForResponse(r => r.url() === api && r.request().method() === 'POST'),
      key ? button.press(key) : button.click(),
    ]);
    assert.deepEqual(writes, expected);
  };
  const panel = page.locator('.bt-page');
  const remote = panel.locator('[data-device="' + address + '"]');
  const inspect = async (view, surface) => {
    await checkAccessibility();
    assert.ok(await surface.evaluate(el => [document.documentElement, el,
      ...el.querySelectorAll('.cw-dialog__body, .cw-dialog__foot, [data-device]')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), view + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, view + '-' + width + '.png'), animations: 'disabled',
    });
  };
  await page.route(capabilities, features);
  await page.route(api, respond);
  try {
    await page.goto(base + '/system/diagnostics/bluetooth');
    await page.locator('[data-bt=unsupported]').waitFor();
    assert.equal(reads, 0);
    assert.deepEqual(writes, []);
    supported = true;
    if (width === 320) {
      status.enabled = true;
      await page.reload();
      await page.locator('[data-bt=unavailable]').waitFor();
      assert.equal(await panel.locator('.bt-scan button:enabled').count(), 0);
      status.enabled = false;
    }
    await page.reload();
    await page.locator('[data-bt=off]').waitFor();
    const radio = panel.getByRole('switch', { name: /^(블루투스|Bluetooth|蓝牙)$/ });
    await change(radio, { action: 'radio', enabled: true }, { enabled: true, available: true });
    const scan = panel.locator('.bt-scan button');
    if (width === 320) {
      // Discovery results can arrive on the next status poll.
      await change(scan, { action: 'scan' }, { discovering: true });
      Object.assign(status, { discovering: false, devices: [nearby] });
    } else await change(scan, { action: 'scan' }, { devices: [nearby] });
    await remote.locator('.bt-pair').waitFor();
    await inspect('bluetooth-scan', panel);
    const dongle = panel.locator('[data-dongle][data-address="' + address + '"]');
    for (const value of [address, '']) {
      const previous = value ? '' : address;
      await change(dongle.locator('.bt-dongle-use'), { action: 'dongle', previous, address: value }, { obd_address: value }, 'Enter');
      // The selected dongle leaves the remote lists until it is no longer used.
      await dongle.and(panel.locator(value ? '[data-dongle=selected]' : '[data-dongle=found]')).waitFor();
      assert.equal(await remote.count(), value ? 0 : 1);
      if (value) await inspect('bluetooth-dongle', panel);
    }

    const pin = width === 320;
    const prompt = { id: 'ab'.repeat(16), kind: pin ? 'pin' : 'confirm', value: pin ? '' : '123456' };
    if (width === 844) {
      prompt.kind = 'service';
      prompt.value = '00001124-0000-1000-8000-00805f9b34fb';
    }
    await change(remote.locator('.bt-pair'), { action: 'pair', address }, { pairing: address, prompt });
    const pairing = page.locator('dialog.bt-pairing');
    const answer = pairing.locator('.bt-answer');
    if (pin) {
      await pairing.locator('#bt-pin').waitFor();
      assert.ok(await answer.isDisabled());
      const field = pairing.locator('#bt-pin');
      await field.fill('0123');
      await page.waitForResponse(r => r.url() === api && r.request().method() === 'GET');
      assert.equal(await field.inputValue(), '0123');
    } else {
      await pairing.getByText(prompt.value).waitFor();
    }
    await inspect('bluetooth-pair', pairing);
    if (width === 1280) await pairing.getByRole('switch').click();
    await change(answer, { action: 'answer', id: prompt.id, value: pin ? '0123' : 'yes' },
      { pairing: null, prompt: null, devices: [paired] });
    await pairing.waitFor({ state: 'hidden' });
    if (width === 1280) {
      await page.locator('dialog.bt-editor[open]').waitFor();
      await page.keyboard.press('Escape');
    }
    await page.locator('dialog.bt-editor').waitFor({ state: 'hidden' });
    await change(remote.locator('.bt-connect'), { action: 'connect', address }, { devices: [connected] });
    await remote.locator('.bt-disconnect').waitFor();
    assert.ok((await remote.innerText()).includes('87'));

    const editor = page.locator('dialog.bt-editor');
    await remote.locator('.bt-edit').click();
    const learn = editor.locator('.bt-learn');
    const save = editor.locator('.bt-save');
    const button = editor.locator('[data-setting=button]').getByRole('combobox');
    assert.equal(await button.getAttribute('data-value'), 'key:30');
    await change(learn, { action: 'learn', address, enabled: true }, { learning: address, button: token });
    await editor.locator('output').filter({ hasText: token }).waitFor();
    assert.ok(await save.isDisabled());
    await change(learn, { action: 'learn', address, enabled: false }, { learning: null, button: null });
    await editor.locator('[data-setting=enabled]').getByRole('switch').click();
    assert.equal(await button.getAttribute('data-value'), 'key:115');
    const binding = editor.locator('[data-setting=double]').getByRole('combobox');
    await binding.press('Enter');
    await binding.press('End');
    await binding.press('Enter');
    assert.equal(await binding.getAttribute('data-value'), 'carrotCruise');
    assert.ok(await learn.isDisabled());
    await inspect('bluetooth-editor', editor);
    const config = { ...paired.config, enabled: true, mapping: { ...paired.config.mapping, [token]: 'carrotCruise' } };
    await change(save, { action: 'save', address, config }, { devices: [{ ...connected, config }] });
    await editor.locator('.bt-learn:enabled').waitFor();
    const disconnected = { devices: [{ ...paired, config }] };
    if (width === 1280) {
      // A link loss during learning must clear stale input without discarding the editor.
      await change(learn, { action: 'learn', address, enabled: true }, { learning: address, button: token });
      await editor.locator('output').waitFor();
      // The daemon may retain the session and its last event after the link drops.
      Object.assign(status, disconnected);
      await editor.locator('[data-bt=disconnected]').waitFor();
      await editor.locator('output').waitFor({ state: 'detached' });
      assert.ok(await editor.isVisible());
      await change(learn, { action: 'learn', address, enabled: false }, { learning: null, button: null });
      assert.ok(await learn.isDisabled());
    }
    await page.keyboard.press('Escape');
    await editor.waitFor({ state: 'hidden' });

    if (width !== 1280) await change(remote.locator('.bt-disconnect'), { action: 'disconnect', address }, disconnected);
    await remote.locator('.bt-connect').waitFor();
    await remote.locator('.bt-forget').click();
    const forget = page.locator('dialog.bt-confirm-forget');
    await forget.locator('.cw-dialog__foot .cw-btn--secondary').click();
    await forget.waitFor({ state: 'hidden' });
    assert.deepEqual(writes, expected);
    await remote.locator('.bt-forget').click();
    await change(forget.locator('.cw-btn--danger'), { action: 'forget', address }, { devices: [] });
    await forget.waitFor({ state: 'hidden' });
    await remote.waitFor({ state: 'detached' });

    // A matching name alone must never enable B1 registration.
    const board = { ...nearby, address: '02:11:22:33:44:66', name: 'Carrot-B1', b1: true };
    const idle = { address: null, selected: null, state: 'idle', firmware: 'waiting' };
    const candidate = panel.locator('[data-device="' + board.address + '"]');
    const monitor = panel.locator('[data-bt=b1]');
    await change(scan, { action: 'scan' }, { b1: idle, devices: [board, { ...nearby, name: board.name }] });
    await candidate.locator('.bt-b1-select').waitFor();
    assert.equal(await candidate.locator('.bt-pair').count(), 0);
    assert.equal(await remote.locator('.bt-b1-select').count(), 0);
    assert.equal(await panel.locator('.bt-b1-select').count(), 1);
    const pending = { ...idle, selected: board.address, state: 'pending' };
    await change(candidate.locator('.bt-b1-select'), { action: 'b1_register', address: board.address },
      { b1: pending, devices: [] }, 'Enter');
    await monitor.waitFor();
    const summary = monitor.getByRole('status');
    const pendingText = await summary.innerText();
    assert.ok(pendingText.trim());
    if (width === 320) {
      // Enrollment can complete after the POST while discovery is already over.
      status.b1 = { ...pending, address: board.address, state: 'ready', firmware: 'current',
        lamps: { left: true, right: false } };
      await summary.filter({ hasText: 'CAN' }).waitFor();
      const text = bluetoothText[await page.locator('html').getAttribute('lang')];
      assert.ok((await summary.innerText()).includes(text));
      assert.notEqual(await summary.innerText(), pendingText);
      await inspect('bluetooth-b1', panel);
      await change(radio, { action: 'radio', enabled: false },
        { enabled: false, available: false, b1: { ...status.b1, state: 'offline' } });
      await panel.locator('[data-bt=off]').waitFor();
      assert.ok(!(await summary.innerText()).includes('CAN'));
      assert.ok(await monitor.getByRole('button').isDisabled(), 'the list stays but waits for the radio');
      await change(radio, { action: 'radio', enabled: true }, { enabled: true, available: true });
    }
    await monitor.getByRole('button').click();
    await forget.getByText(board.name).waitFor();
    await change(forget.locator('.cw-btn--danger'), { action: 'b1_forget', address: board.address },
      { b1: { ...idle, state: 'disabled' } });
    await forget.waitFor({ state: 'hidden' });
    await monitor.waitFor({ state: 'detached' });
    assert.deepEqual(writes, expected);
  } finally {
    await page.unroute(api, respond);
    await page.unroute(capabilities, features);
  }
}
