import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { popularCopy } from '../apps/web/src/device/settings/popularLabels.ts';

export function popularTrial(light) {
  const base = '/api/v1/settings/popular';
  const calls = [];
  return {
    features: ['setting_popular_values', 'refresh_setting_popular_values'], calls, light,
    respond(route, path) {
      const method = route.request().method();
      assert.equal(path, method === 'POST' ? base + '/refresh' : base);
      calls.push(method);
      const empty = calls.length > 3;
      return route.fulfill({ json: {
        status: calls.length === 3 ? 'stale' : 'ready',
        upload: 'disabled', fetched_at: 1700000000,
        popular_values: empty ? {} : {
          [light.name]: { sample: calls.length === 1 ? 20 : 25,
            top_values: [{ value: 42, count: 10 }, { value: 37, count: 4 }] },
        },
      } });
    },
  };
}

export async function checkPopular(page, trial, settings, checkAccessibility) {
  const t = popularCopy[await page.locator('html').getAttribute('lang')];
  const tab = name => page.getByRole('tab', { name, exact: true });
  assert.deepEqual(trial.calls, []);
  await tab(t.description).press('ArrowRight');
  const panel = page.getByRole('tabpanel', { name: t.popular });
  const rows = panel.locator('.setting-popular-row');
  await rows.last().waitFor();
  assert.equal(await rows.count(), 2);
  assert.match(await rows.first().innerText(), /10/);
  assert.match(await rows.last().innerText(), /4/);
  assert.equal(await rows.last().getAttribute('data-active'), 'true');
  await rows.first().press('Tab');
  assert.ok(await rows.last().evaluate(el => getComputedStyle(el).outlineStyle !== 'none'));
  await checkAccessibility();
  assert.equal(await page.evaluate(() => document.documentElement.scrollWidth > innerWidth), false);
  if (process.env.CARROT_SCREENSHOTS) await page.screenshot({
    path: resolve(process.env.CARROT_SCREENSHOTS, 'popular-' + page.viewportSize().width + '.png'),
  });
  // Picking a value saves it, and the history names where it came from.
  const current = page.locator('dialog[open] dd').first();
  const picked = () => settings.changes.filter(row => row.name === trial.light.name).map(row => [row.next, row.source]);
  await rows.first().click();
  await current.filter({ hasText: '42%' }).waitFor();
  await page.locator('.cw-toast[data-open=true]').filter({ hasText: '42%' }).waitFor();
  await rows.last().click();
  await current.filter({ hasText: '37%' }).waitFor();
  await rows.last().and(page.locator('[data-active=true]')).waitFor();
  await page.locator('.cw-toast[data-open=true]').filter({ hasText: '37%' }).waitFor();
  assert.deepEqual(picked(), [[37, 'popular'], [42, 'popular']]);
  assert.equal(trial.light.writes, 2);
  const refresh = panel.getByRole('button', { name: t.refresh });
  await refresh.click();
  await panel.getByText(t.sample.replace('{count}', '25')).waitFor();
  await refresh.click();
  await panel.getByText(t.stale).waitFor();
  assert.equal(await rows.count(), 2);
  await refresh.click();
  await panel.getByText(t.empty).waitFor();
  assert.equal(await rows.count(), 0);
  assert.deepEqual(trial.calls, ['GET', 'POST', 'POST', 'POST']);
  const history = page.getByRole('tab', { name: t.history });
  await history.click();
  await page.getByRole('tabpanel', { name: t.history }).waitFor();
  await tab(t.description).click();
}
