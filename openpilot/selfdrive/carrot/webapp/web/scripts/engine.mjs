import { chromium, webkit } from 'playwright-core';

/** Chrome, or with CARROT_TEST_ENGINE=webkit the engine of every iPhone browser as it was in iOS 16. */
export async function launch() {
  if (process.env.CARROT_TEST_ENGINE !== 'webkit') {
    return chromium.launch({ channel: 'chrome', executablePath: process.env.CARROT_TEST_CHROME });
  }
  const browser = await webkit.launch();
  for (const open of ['newContext', 'newPage']) {
    const original = browser[open].bind(browser);
    browser[open] = async options => {
      const target = await original(options);
      await target.addInitScript(withoutNewerFeatures);
      return target;
    };
  }
  return browser;
}

function withoutNewerFeatures() {
  // Safari 17
  for (const name of ['popover', 'showPopover', 'hidePopover', 'togglePopover']) delete HTMLElement.prototype[name];
  // Safari 16.4
  window.CSSStyleSheet = new Proxy(CSSStyleSheet, { construct() { throw new TypeError('Illegal constructor'); } });
  delete Document.prototype.adoptedStyleSheets;
}

/** Choose by the visible label, in the page's own list or in the browser's. */
export async function choose(select, label, exact = true) {
  if (await select.evaluate(node => node.tagName === 'SELECT')) {
    const index = await select.evaluate((node, [label, exact]) => [...node.options]
      .findIndex(({ text }) => exact ? text === label : text.includes(label)), [label, exact]);
    return select.selectOption({ index });
  }
  await select.click();
  await select.page().getByRole('option', { name: label, exact }).click();
}
