import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';
import test from 'node:test';
import { CarrotHudDataBridge } from '../src/features/drive/contents/vision/hud/data_bridge.js';

test('unknown Naver road limit does not reuse payload fallback speed', () => {
  const window = {};
  const context = vm.createContext({ window });
  vm.runInContext(readFileSync(new URL('../js/realtime/mini_hud_model.js', import.meta.url), 'utf8'), context);
  const model = window.CarrotMiniHudModel.build({ speedLimitKph: 80 }, { carrotMan: {
    naviLifecycle: 'guiding', naviOwner: 'naver_v1', nRoadLimitSpeed: 0,
  }});
  assert.equal(model.roadLimit, '--');
});

test('mini HUD keeps full maneuver labels and the short HDA label', () => {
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
  const window = { CarrotHudDataBridge, addEventListener() {} };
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
  for (const [desiredSource, label] of [
    ['stock_turn', 'TURN'], ['vturn', 'VTURN'], ['route', 'CURVE'], ['hda_ramp', 'RAMP'], ['atc', 'FORK'],
  ]) {
    const next = window.CarrotMiniHudModel.build({ vSetKph: 30 }, { carrotMan: {
      desiredSource, desiredSpeed: 40, xTurnInfo: 3, decelProvider: 'tmap_legacy',
    }});
    window.CarrotMiniHud.render(next);
    assert.equal(nodes.get('[data-mini-hud-temp-label]').textContent, label);
    assert.equal(next.temp.decel, false);
    assert.equal(nodes.get('[data-mini-hud-temp-speed]').textContent, '40');
  }
});
