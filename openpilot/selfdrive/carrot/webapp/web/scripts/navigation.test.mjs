import assert from 'node:assert/strict';
import test from 'node:test';
import { createDeviceNavigation } from '../apps/web/src/device/navigation.ts';

const key = 'cw-device-last-page-v1';

function open(href, saved = {}, layers = { listen: () => () => {}, navigate: write => write() }) {
  const browser = new EventTarget();
  const location = browser.location = new URL(href, 'https://device.invalid');
  const entries = [href];
  const changes = [];
  browser.localStorage = {
    getItem: name => saved[name] ?? null,
    setItem: (name, value) => { saved[name] = value; },
  };
  browser.history = {
    replaceState(_, __, target) {
      entries[entries.length - 1] = target;
      location.href = new URL(target, location).href;
    },
    pushState(_, __, target) {
      entries.push(target);
      location.href = new URL(target, location).href;
    },
    back() {
      if (entries.length > 1) entries.pop();
      location.href = new URL(entries.at(-1), location).href;
      browser.dispatchEvent(new Event('popstate'));
    },
  };
  const navigation = createDeviceNavigation(layers, route => changes.push(route.href), browser);
  return { ...navigation, changes, entries, saved, back: browser.history.back };
}

test('bookmarks and old hash routes replace the initial entry, including replay and preferences', () => {
  for (const [source, target] of [
    ['/', '/settings'], ['/index.html#/drive', '/drive'], ['/#carrot', '/drive'],
    ['/?page=setting', '/settings'], ['/#/tools', '/system'], ['/navigation.html', '/navigation'],
    ['/system/terminal?session=hidden', '/terminal'], ['/#/system/terminal', '/terminal'],
    ['/drive/replay/seg-1', '/logs?video=seg-1'],
    ['/#/logs/replay/00000012--abc123def4--7?demo=1', '/logs?video=00000012--abc123def4--7'],
    ['/system/web?tab=upload', '/system/diagnostics?focus=upload'],
    ['/system/web?tab=navigation', '/system/navigation'], ['/system/display', '/system'],
    ['/system/device?group=display', '/system'], ['/system/device?group=navigation', '/system/navigation'],
    ['/system?panel=vehicle', '/system/vehicle'], ['/system/update/git/', '/system/update/git'],
    ['/#/settings/ATC?group=ATC_VNAVI&item=Speed&query=hidden', '/settings/ATC?group=ATC_VNAVI&item=Speed'],
  ]) {
    const { initial, entries, changes } = open(source);
    assert.deepEqual(entries, [target], source);
    assert.deepEqual(initial, { page: target.split(/[/?]/)[1], path: target.split('?')[0], href: target });
    assert.deepEqual(changes, []);
    assert.deepEqual(open(target).initial, initial, 'canonical link survives refresh');
  }
});

test('only allowlisted top-level menus survive a new visit', () => {
  const saved = { 'carrot_web_last_page': 'tools', 'cw-last-page-v1': 'terminal' };
  const app = open('/', saved);
  assert.equal(app.initial.href, '/system');
  app.navigate('/navigation');
  assert.equal(saved[key], '/drive');
  app.navigate('/logs?video=seg-1&analysis=1&at=42');
  app.navigate('/terminal');
  assert.equal(saved[key], '/logs');
  assert.equal(open('/?video=seg-2', saved).initial.href, '/logs');
  app.navigate('/system/danger?confirm=1');
  assert.equal(open('/', saved).initial.href, '/system');
  app.navigate('/settings/ATC?group=ATC_VNAVI');
  assert.deepEqual(saved, { 'carrot_web_last_page': 'tools', 'cw-last-page-v1': 'terminal', [key]: '/settings' });
  for (const value of ['/terminal', '/support/terminal/id', '/logs?video=seg-1', '/system/update', '/navigation', 'constructor']) {
    assert.equal(open('/', { [key]: value }).initial.href, '/settings');
  }
  assert.equal(open('/', { 'carrot_web_last_page': 'terminal' }).initial.href, '/settings');
  const denied = new Proxy({}, { get() { throw Error(); }, set() { throw Error(); } });
  const privateWindow = open('/', denied);
  privateWindow.navigate('/logs/trips/t1');
  assert.deepEqual(privateWindow.entries, ['/settings', '/logs/trips/t1']);
});

test('reject unknown paths and nested URLs, drop unrecognized and ambiguous selectors', () => {
  const app = open('/drive');
  for (const url of [
    '//other.invalid/logs', 'https://other.invalid/#/terminal', '/api/unknown', '/system/fake',
    '/support/terminal/id', '/guest', '/logs/replay/../terminal', '/logs/replay/%2Fother',
    '/#/logs/replay/https://other.invalid', '/drive/replay/' + 'x'.repeat(129), '/settings/a/b',
  ]) app.navigate(url);
  assert.deepEqual(app.entries, ['/drive']);
  app.navigate('/logs?video=a&video=b&at=36&token=hidden#hidden');
  app.navigate('/logs?video=https%3A%2F%2Fother.invalid&filter=screen&sort=oldest');
  app.navigate('/system/update?operation=install&search=hidden');
  app.navigate('/settings?group=..%2Ffoo&dialog=confirm&item=http%3A%2F%2Fother.invalid');
  assert.deepEqual(app.changes, ['/logs', '/logs?filter=screen&sort=oldest', '/system/update', '/settings']);
});

test('same-page guard pops do not steal focus or undo a queued selection', () => {
  let pending;
  let listening = false;
  const app = open('/drive', {}, {
    listen() { listening = true; return () => { listening = false; }; },
    navigate(write) { pending = write; },
  });
  assert.equal(listening, true);
  app.navigate('/system/diagnostics/bluetooth');
  app.back(); // layer guard returns to the same URL
  assert.deepEqual(app.changes, []);
  pending();
  app.navigate('/system/diagnostics/obd', true);
  pending();
  app.back();
  assert.deepEqual(app.changes, ['/system/diagnostics/bluetooth', '/system/diagnostics/obd', '/drive']);
  assert.equal(app.saved[key], '/drive');
  app.navigate('/terminal');
  app.dispose();
  pending();
  assert.equal(listening, false);
  assert.deepEqual(app.entries, ['/drive']);
});
