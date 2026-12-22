import assert from 'node:assert/strict';
import { resolve } from 'node:path';
import { driveLayoutCopy } from '../apps/web/src/shared/lib/drive-copy/index.ts';

export async function checkDrive(page, base, checkAccessibility) {
  const viewport = page.viewportSize();
  await page.goto(base + '/drive');
  const workspace = page.locator('.drive-workspace');
  const pane = page.locator('[data-slot=area1]');
  const expanded = page.locator('.drive-workspace[data-fullscreen=true]');
  const dialog = page.locator('.drive-layout-dialog[open]');
  const copy = driveLayoutCopy[await page.locator('html').getAttribute('lang')];
  const open = async () => {
    const handle = page.locator('.drive-dock-wrap[data-collapsed=true] .drive-dock-handle');
    if (await handle.isVisible()) await handle.click();
    await page.locator('.drive-dock__btn--layout').click();
    await dialog.waitFor();
  };
  await pane.waitFor();
  assert.equal(await workspace.locator('[data-demo]').count(), 0);
  assert.equal(await page.locator('[data-reading]').count(), 0);
  await checkAccessibility();
  await open();
  await dialog.getByRole('button', { name: copy.driveLayoutModeSplit, exact: true }).click();
  await dialog.locator('.drive-layout__field--2 [role=combobox]').click();
  await page.getByRole('option', { name: copy.driveContentInsights }).click();
  await checkAccessibility();
  await page.keyboard.press('Escape');
  await dialog.waitFor({ state: 'hidden' });
  await page.locator('[data-slot=area2] .drive-insights').waitFor();
  const divider = page.locator('.drive-divider');
  await divider.press('Home');
  await page.locator('.drive-divider[aria-valuenow="30"]').waitFor();
  await divider.press('End');
  await page.locator('.drive-divider[aria-valuenow="70"]').waitFor();
  assert.equal(await expanded.count(), 0);
  await divider.press(await divider.getAttribute('aria-orientation') === 'horizontal' ? 'ArrowUp' : 'ArrowLeft');
  await page.locator('.drive-divider[aria-valuenow="65"]').waitFor();
  await checkAccessibility();
  if (process.env.CARROT_SCREENSHOTS) {
    await page.screenshot({ path: resolve(process.env.CARROT_SCREENSHOTS, 'drive-' + viewport.width + '.png'), animations: 'disabled' });
  }
  if (viewport.width === 320) await pane.tap();
  else await pane.click();
  await expanded.waitFor();
  assert.equal(await expanded.locator('[data-slot]').count(), 2);
  await open();
  await page.goBack();
  await dialog.waitFor({ state: 'hidden' });
  await expanded.waitFor();
  await page.goBack();
  await expanded.waitFor({ state: 'hidden' });
  await page.waitForURL(base + '/drive');
  await page.setViewportSize({ width: viewport.height, height: viewport.width });
  await page.locator('.drive-workspace[data-mode=area_1]').waitFor();
  await page.setViewportSize(viewport);
  await page.locator('.drive-divider[aria-valuenow="65"]').waitFor();
  await page.locator('.drive-fullscreen-toggle').press('Enter');
  await expanded.waitFor();
  await page.keyboard.press('Escape');
  await expanded.waitFor({ state: 'hidden' });
  await page.locator('nav a[href="/logs"]:visible').click();
  await page.locator('nav a[href="/drive"]:visible').click();
  await page.locator('.drive-divider[aria-valuenow="65"]').waitFor();
}
