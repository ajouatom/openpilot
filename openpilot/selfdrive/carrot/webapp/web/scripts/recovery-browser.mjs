// The page on port 6999 against the disposable trial host: terminal, Git, tools and support.
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { choose, launch } from './engine.mjs';
import { checkAccessibility } from './accessibility.mjs';

const base = process.argv[2];
assert.ok(/^http:\/\/127\.0\.0\.1:\d+$/.test(base), 'Expected a loopback trial host');
const browser = await launch();
const failures = [];

const context = await browser.newContext({ locale: 'ko-KR', viewport: { width: 390, height: 780 }, serviceWorkers: 'block' });
const page = await context.newPage();
page.setDefaultTimeout(8000);
page.on('pageerror', error => failures.push(error.message));
await page.route(url => url.origin !== base, route => {
  failures.push('unexpected HTTP origin');
  return route.abort();
});
// A phone cannot be registered here. Answer for the notice server, which the trial host never asks.
let push = { enabled: false, state: 'ready' };
await page.route('**/api/v1/recovery/push', async route => {
  if (route.request().method() === 'PATCH') push = { ...push, ...route.request().postDataJSON() };
  await route.fulfill({ json: push });
});
await page.addInitScript({ path: createRequire(import.meta.url).resolve('axe-core/axe.min.js') });

async function inspect(name) {
  // The marked choice moves along one frame after the page changed its size.
  await page.evaluate(() => new Promise(done => requestAnimationFrame(() => requestAnimationFrame(done))));
  await checkAccessibility(page);
  const wide = await page.evaluate(() => [document.documentElement,
    ...document.querySelectorAll('.recovery-wrap, .recovery-head, .recovery-toolbar, dialog[open], .cw-dialog__body')]
    .filter(node => node.scrollWidth > node.clientWidth + 1).map(node => node.className || node.tagName));
  assert.deepEqual(wide, [], name + ' horizontal overflow');
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, `recovery-${name}-${page.viewportSize().width}.png`), animations: 'disabled',
  });
}
const button = name => page.locator('.recovery-toolbar__actions').getByRole('button', { name, exact: true });
const item = name => page.locator('.cw-action-menu__item').filter({ hasText: name });
const dialog = page.locator('dialog[open]').last();
const toast = text => page.locator('.cw-toast').filter({ hasText: text }).first().waitFor();
const link = text => page.locator('.recovery-link').filter({ hasText: text }).waitFor();
const lines = page.locator('.terminal-screen .xterm-rows');
const close = () => dialog.locator('.cw-dialog__head button').click();

try {
  await page.goto(base);
  await link('연결됨');
  await page.locator('.recovery-toolbar .system-terminal__path').filter({ hasText: 'login' }).waitFor();
  assert.equal(await page.title(), 'Carrot Recovery · 6999');
  await inspect('light');

  // The shell of the device, also after it ends.
  const type = async line => {
    await page.locator('.xterm-helper-textarea').focus();
    await page.keyboard.type(line);
    await page.keyboard.press('Enter');
  };
  await type('echo shell-$((40 + 2))');
  await lines.filter({ hasText: 'shell-42' }).waitFor();
  // Output can be copied, and a command pasted, without a keyboard.
  await page.locator('[data-terminal-key=copy]').click();
  assert.ok((await dialog.locator('textarea').inputValue()).includes('shell-42'));
  await inspect('copy');
  await dialog.getByRole('button', { name: '복사', exact: true }).click();
  await toast('복사했습니다.');
  await page.locator('[data-terminal-key=paste]').click();
  await dialog.locator('textarea').fill('echo pasted-$((40 + 2))\n');
  await dialog.getByRole('button', { name: '실행', exact: true }).click();
  await lines.filter({ hasText: 'pasted-42' }).waitFor();
  await type('exit');
  await link('재연결중');
  await link('연결됨');
  await type('echo again-$((40 + 2))');
  await lines.filter({ hasText: 'again-42' }).waitFor();

  await page.locator('.recovery-status').getByText('다크').click();
  await page.waitForFunction(() => document.documentElement.dataset.theme === 'dark');
  for (const width of [320, 390, 844, 1280]) {
    await page.setViewportSize({ width, height: width === 844 ? 390 : 780 });
    await inspect('dark');
  }
  await page.setViewportSize({ width: 390, height: 780 });

  // Git: read, then install what the check found.
  await button('Git').click();
  assert.equal(await page.locator('.cw-action-menu__item').count(), 9);
  await inspect('git');
  for (const title of ['사용하지 않는 로컬 브랜치 정리', '현재 커밋의 파일 복구']) {
    await item(title).click();
    const submit = dialog.locator('.device-confirm__submit');
    await submit.waitFor();
    assert.equal(await submit.innerText(), title);
    assert.ok(await submit.isEnabled());
    await dialog.locator('.device-confirm__cancel').click();
    await button('Git').click();
  }
  await item('커밋 기록').click();
  await dialog.getByText('1.0').first().waitFor();
  await inspect('history');
  await close();
  await button('Git').click();
  await item('업데이트').click();
  const install = dialog.locator('.device-update__install');
  await dialog.locator('.device-update__check, .device-update__install').first().waitFor();
  if (!await install.isVisible()) await dialog.locator('.device-update__check').click();
  await install.waitFor();
  await inspect('update');
  await install.click();
  await page.locator('.device-update__confirm .device-confirm__submit').click();
  await install.waitFor({ state: 'hidden' });
  await dialog.locator('.device-update__reboot').waitFor();
  await inspect('installed');
  await close();

  // Choose another model and restore the original choice without touching this boot.
  await button('Tools').click();
  await item('내장 모델').click();
  const select = dialog.getByRole('combobox');
  const save = dialog.getByRole('button', { name: '다음 부팅에 사용' });
  await select.waitFor();
  const models = async () => (await page.request.get(base + '/api/v1/system/models')).json();
  const original = await models();
  assert.equal(original.internal.pending, 'cd210');
  assert.ok(await save.isDisabled());
  await choose(select, 'K-model Nav', false);
  assert.equal((await models()).internal.pending, original.internal.pending);
  await inspect('model');
  await save.click();
  await dialog.getByText('저장됨', { exact: true }).waitFor();
  // A failed refresh must not prompt another write after a verified save.
  const endpoint = '**/api/v1/system/models';
  const offline = route => route.fulfill({ status: 503 });
  await page.route(endpoint, offline);
  await page.evaluate(() => window.dispatchEvent(new Event('online')));
  await dialog.getByRole('alert').filter({ hasText: '모델 선택을 저장했지만' }).waitFor();
  await page.unroute(endpoint, offline);
  await dialog.getByRole('button', { name: '다시 시도', exact: true }).click();
  await select.waitFor();
  const pin = await models();
  assert.equal(pin.internal.pending, 'k-model');
  assert.equal(pin.internal.current, original.internal.current);
  await choose(select, 'CD210', false);
  await save.click();
  await dialog.getByText('저장됨', { exact: true }).waitFor();
  const restored = await models();
  assert.equal(restored.internal.pending, original.internal.pending);
  await close();

  // Tools: the switch keeps the menu open, and a restart is asked for twice.
  await button('Tools').click();
  const notice = item('CWP Push');
  assert.equal(await notice.getAttribute('aria-checked'), 'false');
  await notice.click();
  await toast('CWP Push on');
  assert.equal(await notice.getAttribute('aria-checked'), 'true');
  await inspect('tools');
  const [log] = await Promise.all([page.waitForEvent('download'), item('download tmux log').click()]);
  assert.equal(log.suggestedFilename(), 'carrot-tmux.txt');
  await toast('tmux log captured');
  await button('Tools').click();
  await item('send tmux log').click();
  await toast('send tmux log failed');
  await button('Tools').click();
  await item('rebuild').click();
  await dialog.getByText('Clean the build cache').waitFor();
  await inspect('rebuild');
  await dialog.getByRole('button', { name: 'Rebuild', exact: true }).click();
  await toast('Rebooting');
  await button('Tools').click();
  await item('reboot').last().click();
  await dialog.getByRole('button', { name: 'Next', exact: true }).click();
  await dialog.getByText('Really reboot').waitFor();
  await dialog.getByRole('button', { name: 'Reboot', exact: true }).click();
  await page.locator('dialog[open]').waitFor({ state: 'hidden' });
  await toast('Rebooting');

  // Remote support keeps running when its panel closes.
  await button('지원').click();
  await inspect('support');
  await dialog.locator('input[name=issue]').fill('점검');
  await dialog.getByRole('button', { name: '시작', exact: true }).click();
  await dialog.getByText('대기중').waitFor();
  assert.match(await dialog.locator('.support-pin').inputValue(), /^\d{6}$/);
  assert.ok(await dialog.locator('input[name=issue]').isDisabled());
  await close();
  await page.locator('.recovery-support[data-state=active]').filter({ hasText: '대기' }).click();
  await dialog.getByRole('button', { name: '중지', exact: true }).click();
  await dialog.getByText('중지됨', { exact: true }).waitFor();
  await close();

  // The page notices a server that went away, and comes back by itself.
  await context.setOffline(true);
  await button('Reconnect').click();
  await link('재연결중');
  await context.setOffline(false);
  await link('연결됨');
  assert.deepEqual(failures, []);
  console.log('recovery page checked');
} catch (error) {
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'recovery-failed.png') });
  console.error(failures);
  throw error;
} finally {
  await browser.close();
}
