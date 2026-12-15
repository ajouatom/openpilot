import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import test from 'node:test';

test('unknown Naver road limit does not reuse payload fallback speed', () => {
  const window = {};
  const context = vm.createContext({ window });
  vm.runInContext(readFileSync(new URL('../js/realtime/mini_hud_model.js', import.meta.url), 'utf8'), context);
  const model = window.CarrotMiniHudModel.build({ speedLimitKph: 80 }, { carrotMan: {
    naviLifecycle: 'guiding', naviOwner: 'naver_v1', nRoadLimitSpeed: 0,
  }});
  assert.equal(model.roadLimit, '--');
});

test('mini HUD shows HDA reduction with no navigation owner', () => {
  const nodes = new Map();
  function node() {
    return { dataset: {}, style: { setProperty() {} }, classList: { toggle() {} },
      setAttribute() {}, addEventListener() {}, textContent: '', hidden: false };
  }
  const root = node();
  root.querySelector = selector => {
    if (!nodes.has(selector)) nodes.set(selector, node());
    return nodes.get(selector);
  };
  const window = { addEventListener() {} };
  const document = { documentElement: { lang: 'en' }, getElementById: () => root,
    createElement: () => ({ getContext: () => ({ measureText: () => ({ width: 10 }) }) }) };
  const context = vm.createContext({ window, document, requestAnimationFrame: () => 1,
    localStorage: { getItem() { return null; }, setItem() {} }, setTimeout: () => 1 });
  for (const name of ['mini_hud_model.js', 'mini_hud.js']) {
    vm.runInContext(readFileSync(new URL(`../js/realtime/${name}`, import.meta.url), 'utf8'), context);
  }
  const model = window.CarrotMiniHudModel.build({ vSetKph: 80 }, { carrotMan: {
    naviLifecycle: 'idle', naviOwner: '', desiredSource: 'hda', decelProvider: 'hda', desiredSpeed: 40,
  }});
  window.CarrotMiniHud.render(model);
  assert.equal(nodes.get('[data-mini-hud-temp-speed]').textContent, '40');
  assert.equal(nodes.get('[data-mini-hud-temp-label]').textContent, 'HDA');
});

test('mini HUD mode follows navigation speed data as on carrot-wip', () => {
  const window = {};
  const context = vm.createContext({ window });
  vm.runInContext(readFileSync(new URL('../js/realtime/mini_hud_model.js', import.meta.url), 'utf8'), context);
  const build = carrotMan => window.CarrotMiniHudModel.build({}, { carrotMan });
  // An SDI alert shows even when no owner is guiding.
  const alert = build({ naviLifecycle: 'idle', naviOwner: '', xSpdType: 1, xSpdDist: 300, activeCarrot: 2 });
  assert.equal(alert.source, 'nav');
  assert.equal(alert.alert.visible, true);
  // A stock bump, curve or section deceleration (activeCarrot 4-6) is nav too.
  assert.equal(build({ naviLifecycle: 'idle', activeCarrot: 5 }).source, 'nav');
  // A connected owner with no speed data is stock, labelled as such.
  const quiet = build({ naviLifecycle: 'guiding', naviOwner: 'tmap_legacy', activeCarrot: 1 });
  assert.equal(quiet.source, 'stock');
  assert.equal(quiet.sourceLabel, 'STOCK');
  assert.equal(build({ naviLifecycle: 'guiding', naviOwner: 'tmap_legacy', activeCarrot: 2 }).sourceLabel, 'TMAP');
});
