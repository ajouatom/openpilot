import assert from 'node:assert/strict';
import { resolve } from 'node:path';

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
  const preview = panel.locator('.ssh-preview');
  const current = panel.locator('[data-ssh=current]');
  const proposal = panel.locator('[data-ssh=preview]');
  const apply = panel.locator('.ssh-apply');
  const dialog = page.locator('dialog.ssh-confirm');
  const reason = value => panel.locator('[data-reason="' + value + '"]').waitFor();
  const inspect = async name => {
    await checkAccessibility();
    assert.ok(await page.evaluate(() => [document.documentElement,
      ...document.querySelectorAll('.device-ssh, .device-ssh li, .ssh-confirm[open] .cw-dialog__body, .ssh-confirm[open] .cw-dialog__foot')]
      .every(node => node.scrollWidth <= node.clientWidth + 1)), name + ' horizontal overflow');
    if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
      path: resolve(process.env.CARROT_SCREENSHOTS, name + '-' + width + '.png'), animations: 'disabled',
    });
  };
  const verify = async (section, entry) => {
    await section.filter({ hasText: entry.username }).waitFor();
    const keys = section.locator('li');
    assert.equal(await keys.count(), entry.key_count);
    for (const { fingerprint } of entry.fingerprints) await keys.filter({ hasText: fingerprint }).waitFor();
  };
  const propose = async (entry, button = preview) => {
    candidate = entry;
    const before = previews.length;
    if (button === preview) await input.fill(entry.username);
    await button.click();
    await verify(proposal, entry);
    assert.deepEqual(previews.slice(before), [entry.username]);
    assert.deepEqual(writes, expected);
  };

  await page.route(capabilities, features);
  await page.route(endpoint, respond);
  try {
    await page.goto(base + '/system/diagnostics');
    await page.locator('main a[href="/system/diagnostics?focus=ssh-keys"]').click();
    await page.locator('[data-ssh=unsupported]').waitFor();
    assert.equal(reads, 0);
    enabled.push('read_ssh_keys');
    if (width === 320) {
      status = snapshot('a', previous);
      await page.reload();
      await panel.locator('[data-ssh=readonly]').waitFor();
      await verify(current, previous);
      assert.equal(await panel.locator('.ssh-preview:enabled, .ssh-refresh:enabled, .ssh-remove:enabled').count(), 0);
      status = snapshot('0');
    }
    enabled.push('preview_ssh_keys', 'change_ssh_keys');
    await page.reload();
    await input.fill('invalid/name');
    assert.ok(await preview.isDisabled());
    assert.deepEqual(previews, []);
    candidate = previous;
    await input.fill(previous.username);
    await input.press('Enter');
    await verify(proposal, previous);
    await proposal.locator('h2:focus').press('Escape');
    await proposal.waitFor({ state: 'hidden' });
    assert.ok(await input.evaluate(node => document.activeElement === node));
    await propose(previous);
    await input.fill(add.username);
    await proposal.waitFor({ state: 'hidden' });
    assert.equal(await panel.locator('.ssh-apply:enabled').count(), 0);
    await propose(add);
    await panel.locator('.ssh-cancel').click();
    await proposal.waitFor({ state: 'hidden' });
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
    await verify(current, add);
    assert.equal(await current.locator('time').getAttribute('datetime'), new Date(status.updated_at).toISOString());
    assert.deepEqual(writes, expected);

    if (width === 409) {
      await propose(add, panel.locator('.ssh-refresh'));
      expected.push({ action: 'save', username: add.username, expected: status.revision, digest: add.digest });
      await apply.click();
      await reason('unchanged');
    }
    await propose(refresh, panel.locator('.ssh-refresh'));
    await verify(current, add);
    await inspect('ssh-refresh');
    expected.push({ action: 'save', username: add.username, expected: status.revision, digest: refresh.digest });
    const before = reads;
    if (width === 320) status = snapshot('b', previous); // Another tab replaced the account.
    deny = width === 844;
    await apply.click();
    await reason(width === 320 ? 'conflict' : deny ? 'denied' : 'saved');
    await proposal.waitFor({ state: 'hidden' });
    await verify(current, width === 320 ? previous : deny ? add : refresh);
    if (width === 320) assert.ok(reads > before, 'conflict must reload current keys');
    assert.deepEqual(writes, expected);
    deny = false;

    const remove = panel.locator('.ssh-remove');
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
    assert.equal(await current.locator('li').count(), 0);
    assert.equal(await remove.count(), 0);
  } finally {
    pending?.resolve();
    await page.unroute(endpoint, respond);
    await page.unroute(capabilities, features);
  }
}
