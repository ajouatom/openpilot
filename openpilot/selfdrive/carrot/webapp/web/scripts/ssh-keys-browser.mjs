import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { labels } from '../apps/web/src/device/ssh/labels.ts';

// Metadata only. No key material or external account lookup is needed.
const first = { kind: 'ed25519', fingerprint: 'SHA256:' + 'A'.repeat(43) };
const second = { kind: 'rsa', fingerprint: 'SHA256:' + 'B'.repeat(42) + 'A' };
const previous = { username: 'fixture-old', key_count: 1, fingerprints: [first], digest: '1'.repeat(64) };
const add = { username: 'fixture-user', key_count: 1, fingerprints: [second], digest: '2'.repeat(64) };
const refresh = { ...add, key_count: 2, fingerprints: [first, second], digest: '3'.repeat(64) };

function snapshot(revision, entry) {
  return {
    username: entry?.username ?? '', configured: !!entry, key_count: entry?.key_count ?? 0,
    fingerprints: entry?.fingerprints ?? [], updated_at: entry ? 1797652800000 : null, revision: revision.repeat(64),
  };
}

export async function checkSshKeys(page, base, checkAccessibility) {
  assert.match(base, /^http:\/\/127\.0\.0\.1:\d+$/);
  const width = page.viewportSize().width;
  const capabilities = base + '/api/v1/capabilities';
  const api = base + '/api/v1/ssh-keys';
  const endpoint = api + '**';
  const enabled = ['capabilities'];
  const previews = [], writes = [], expected = [];
  let reads = 0, candidate, pending, deny = false;
  let status = snapshot('0');
  const features = async route => {
    const data = await (await route.fetch()).json();
    return route.fulfill({ json: { ...data, supported_features: enabled } });
  };
  const respond = async route => {
    const request = route.request();
    if (request.url() === api + '/preview') {
      assert.equal(request.method(), 'POST');
      assert.deepEqual(request.postDataJSON(), { username: candidate.username });
      previews.push(candidate.username);
      return route.fulfill({ json: candidate });
    }
    assert.equal(request.url(), api);
    if (request.method() === 'GET') {
      reads++;
      return route.fulfill({ json: status });
    }
    assert.equal(request.method(), 'PATCH');
    const body = request.postDataJSON();
    assert.deepEqual(body, expected[writes.length], 'unexpected SSH key mutation');
    writes.push(body);
    if (pending) await pending.promise;
    if (deny) return route.fulfill({ status: 403 });
    if (body.expected !== status.revision) return route.fulfill({ status: 409 });
    if (body.digest === add.digest && status.username === add.username) return route.fulfill({ json: status });
    status = snapshot(String(writes.length), body.action === 'save' ? candidate : undefined);
    return route.fulfill({ json: status });
  };

  const panel = page.locator('.device-ssh');
  const input = panel.locator('#ssh-username');
  const t = labels[await page.locator('html').getAttribute('lang')];
  const button = name => panel.getByRole('button', { name, exact: true });
  const preview = button(t.lookup);
  const again = button(t.refresh);
  const current = panel.locator('[data-ssh=current]');
  const proposal = panel.locator('[data-ssh=preview]');
  const apply = button(t.add).or(button(t.replace));
  const dialog = page.getByRole('dialog', { name: t.remove, exact: true });
  const reason = value => panel.locator('[data-reason="' + value + '"]').waitFor();
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.device-ssh, .device-ssh li, dialog[open] .cw-dialog__body, dialog[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  const verify = async entry => {
    await current.filter({ hasText: entry.username }).waitFor();
    const keys = panel.locator('li');
    for (const { fingerprint } of entry.fingerprints) await keys.filter({ hasText: fingerprint }).waitFor();
    assert.equal(await keys.count(), entry.key_count);
  };
  const propose = async (entry, trigger = preview) => {
    candidate = entry;
    const before = previews.length;
    if (trigger === preview) await input.fill(entry.username);
    await trigger.click();
    for (const { fingerprint } of entry.fingerprints) await proposal.filter({ hasText: fingerprint }).waitFor();
    await panel.locator('[data-reason=valid]').filter({ hasText: String(entry.key_count) }).waitFor();
    assert.deepEqual(previews.slice(before), [entry.username]);
    assert.deepEqual(writes, expected);
  };

  await page.route(capabilities, features);
  await page.route(endpoint, respond);
  try {
    await page.goto(base + '/system/diagnostics');
    await page.locator('[data-disclosure=ssh-keys] > button').click();
    await page.locator('[data-ssh=unsupported]').waitFor();
    assert.equal(reads, 0);
    enabled.push('read_ssh_keys');
    if (width === 320) {
      status = snapshot('a', previous);
      await page.reload();
      await panel.locator('[data-ssh=readonly]').waitFor();
      await verify(previous);
      assert.equal(await panel.getByRole('button').count(), 0);
      status = snapshot('0');
    }
    enabled.push('preview_ssh_keys', 'change_ssh_keys');
    await page.reload();
    await input.fill('invalid/name');
    await preview.click();
    await reason('invalid');
    assert.equal(await input.getAttribute('aria-invalid'), 'true');
    assert.deepEqual(previews, []);
    candidate = previous;
    await input.fill(previous.username);
    await input.press('Enter');
    await proposal.filter({ hasText: first.fingerprint }).waitFor();
    await input.and(page.locator(':focus')).press('Escape');
    await proposal.waitFor({ state: 'hidden' });
    assert.ok(await input.evaluate(node => document.activeElement === node));
    await propose(previous);
    await input.fill(add.username);
    await proposal.waitFor({ state: 'hidden' });
    assert.ok(await apply.isDisabled());
    assert.deepEqual(writes, []);

    await propose(add);
    await inspect('ssh-preview');
    expected.push({ action: 'save', username: add.username, expected: status.revision, digest: add.digest });
    if (width === 320) {
      pending = Promise.withResolvers();
      await Promise.all([page.waitForRequest(req => req.url() === api && req.method() === 'PATCH'), apply.dblclick()]);
      assert.ok(await apply.isDisabled());
      pending.resolve();
      pending = undefined;
    } else await apply.click();
    await reason('saved');
    await verify(add);
    assert.equal(await input.inputValue(), add.username, 'the saved account stays ready for another check');
    assert.deepEqual(writes, expected);

    if (width === 409) {
      candidate = add;
      await again.click();
      await reason('unchanged');
      assert.ok(await apply.isDisabled(), 'the same keys need no write');
    }
    await propose(refresh, again);
    await verify(add);
    await inspect('ssh-refresh');
    expected.push({ action: 'save', username: add.username, expected: status.revision, digest: refresh.digest });
    const before = reads;
    if (width === 320) status = snapshot('b', previous); // Another tab replaced the account.
    deny = width === 844;
    await apply.click();
    await reason(width === 320 ? 'conflict' : deny ? 'denied' : 'saved');
    await proposal.waitFor({ state: 'hidden' });
    await verify(width === 320 ? previous : deny ? add : refresh);
    if (width === 320) assert.ok(reads > before, 'conflict must reload current keys');
    assert.deepEqual(writes, expected);
    deny = false;

    const remove = panel.getByRole('button', { name: new RegExp('^' + t.remove + ' · ') });
    await remove.click();
    await dialog.waitFor();
    await inspect('ssh-remove');
    await dialog.locator('.cw-dialog__foot .cw-btn--secondary').click();
    await dialog.waitFor({ state: 'hidden' });
    assert.deepEqual(writes, expected);
    await remove.click();
    expected.push({ action: 'remove', expected: status.revision });
    await dialog.locator('.cw-btn--danger').click();
    await reason('removed');
    assert.deepEqual(writes, expected);
    assert.equal(await panel.locator('li').count(), 0);
    assert.equal(await remove.count(), 0);
  } finally {
    pending?.resolve();
    await page.unroute(endpoint, respond);
    await page.unroute(capabilities, features);
  }
}
