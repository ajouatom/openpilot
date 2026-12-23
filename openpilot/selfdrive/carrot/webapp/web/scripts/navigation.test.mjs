import assert from 'node:assert/strict';
import test from 'node:test';
import { recoveryAddress } from '../apps/web/src/device/terminal/recovery-address.ts';
import { createDeviceNavigation } from '../apps/web/src/device/navigation.ts';
import { favoritesHref, searchSettings, settingsPage } from '../apps/web/src/device/settings/queries.ts';
import { currentMenu, parentMenu, searchMenus, topMenu } from '../apps/web/src/device/menus.ts';
import { deviceGroups, stockEn, stockKo, stockZh } from '../apps/web/src/shared/lib/stock-copy/index.ts';

test('CarrotAssist is a diagnostics destination and never carries credentials in history', () => {
  const href = '/system/diagnostics/assistant';
  for (const term of ['CarrotAssist', '도우미', '助手', 'ChatGPT']) {
    assert.ok(searchMenus(term).some(item => item.href === href), term);
  }
  const { initial, entries } = open(href + '?browser_token=private&account_code=private#secret');
  assert.deepEqual(entries, [href]);
  assert.equal(parentMenu(currentMenu(initial)).href, '/system/diagnostics');
});

test('recovery uses only the active device host and is discoverable from the terminal', () => {
  for (const host of ['192.0.2.21', 'carrot.local', '[2001:db8::5]']) {
    const source = new URL('https://owner:secret@' + host + ':7000/terminal?token=private#guest');
    assert.equal(recoveryAddress(source), 'http://' + host + ':6999/');
  }
  for (const term of ['복구', 'recovery', '恢复', '6999']) {
    assert.ok(searchMenus(term).some(item => item.href === '/terminal'));
  }
});

const key = 'cw-device-last-page-v1';

function open(href, saved = {}, layers = { listen: () => () => {}, navigate: write => write() }) {
  const browser = new EventTarget();
  const location = browser.location = new URL(href, 'https://device.invalid');
  const entries = [href];
  const states = [null];
  const changes = [];
  const returns = [];
  browser.localStorage = {
    getItem: name => saved[name] ?? null,
    setItem: (name, value) => { saved[name] = value; },
  };
  browser.history = {
    get state() { return states.at(-1); },
    replaceState(state, __, target) {
      states[states.length - 1] = state;
      entries[entries.length - 1] = target;
      location.href = new URL(target, location).href;
    },
    pushState(state, __, target) {
      states.push(state);
      entries.push(target);
      location.href = new URL(target, location).href;
    },
    back() {
      if (entries.length > 1) { entries.pop(); states.pop(); }
      location.href = new URL(entries.at(-1), location).href;
      browser.dispatchEvent(new Event('popstate'));
    },
  };
  const navigation = createDeviceNavigation(layers, (route, restore) => {
    changes.push(route.href);
    if (restore) returns.push(restore);
  }, browser);
  return { ...navigation, changes, entries, saved, browser, returns, up: navigation.back, back: browser.history.back };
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
    ['/system?panel=info&debug=1', '/system?panel=info'], ['/#/settings?profiles=1', '/settings?profiles=1'],
    ['/settings?profiles=1&panel=fingerprint', '/settings'], ['/settings?profiles=1&profiles=1', '/settings'],
    ['/navigation?from=system&session=secret', '/navigation?from=system'],
    ['/navigation?from=https://other.invalid', '/navigation'],
    ['/system/device?group=invalid', '/system/device'],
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

test('origin-aware Back consumes a visit, including after tab changes and reload', () => {
  const app = open('/drive');
  app.navigate('/system');
  app.browser.scrollY = 375;
  app.navigate('/system/update');
  app.navigate('/system/update/git');
  app.up('/system/update');
  app.back();
  assert.deepEqual(app.entries, ['/drive', '/system']);
  assert.deepEqual(app.returns.at(-1), { link: '/system/update', scroll: 375, search: false });
  app.navigate('/system/device?group=network&search=private', false, true);
  app.navigate('/system/device?group=developer', true);
  assert.doesNotMatch(JSON.stringify(app.browser.history.state), /private/);
  app.dispose();
  const again = createDeviceNavigation({ listen: () => () => {}, navigate: fn => fn() }, () => {}, app.browser);
  assert.equal(again.initial.previous.href, '/system');
  again.back('/system');
  assert.deepEqual(app.entries, ['/drive', '/system']);
  const direct = open('/system/update/git');
  direct.up('/system/update');
  direct.up('/system');
  assert.deepEqual(direct.entries, ['/system']);
});

test('a job detail restores its notification and scroll after tab changes and reload, then the prior search', () => {
  const app = open('/drive');
  app.browser.scrollY = 145;
  app.navigate('/system', false, true);
  app.browser.scrollY = 540;
  const id = 'job-' + 'a1'.repeat(16);
  app.navigate('/system/update/?payload=hidden#debug', false, false, id);
  app.navigate('/system/update/git', true);
  assert.deepEqual(app.entries, ['/drive', '/system', '/system/update/git']);
  assert.deepEqual(app.saved, { [key]: '/system' });
  assert.deepEqual(app.browser.history.state, { cwVisit: {
    href: '/system/update/git', from: '/system', link: '/system/update', notification: id, scroll: 540, search: false,
  } });
  app.dispose();
  const returns = [];
  const again = createDeviceNavigation({ listen: () => () => {}, navigate: fn => fn() },
    (_, restore) => returns.push(restore), app.browser);
  assert.equal(again.initial.previous.href, '/system');
  again.back('/system/update');
  app.back();
  assert.deepEqual(returns, [
    { link: '/system/update', notification: id, scroll: 540, search: false },
    { link: '/system', scroll: 145, search: true },
  ]);
  again.dispose();
});

test('notification navigation rejects external targets and drops malformed job context on write and reload', () => {
  const app = open('/drive');
  app.navigate('//other.invalid/system/update', false, false, 'job-1');
  app.navigate('https://other.invalid/system/update', false, false, 'job-1');
  assert.deepEqual(app.entries, ['/drive']);
  for (const id of ['', 1, { message: 'hidden' }, 'job/1', 'x'.repeat(129)]) {
    app.navigate('/system/update', false, false, id);
    assert.equal('notification' in app.browser.history.state.cwVisit, false);
    app.back();
  }
  app.navigate('/system/update', false, true, 'job-1');
  app.back();
  assert.deepEqual(app.returns.at(-1), { link: '/system/update', scroll: 0, search: true });
  app.navigate('/system/update');
  app.dispose();
  Object.assign(app.browser.history.state.cwVisit, { notification: { message: 'hidden' }, payload: 'hidden' });
  const again = createDeviceNavigation({ listen: () => () => {}, navigate: fn => fn() },
    (_, restore) => { if (restore) app.returns.push(restore); }, app.browser);
  again.navigate('/system/update/git', true);
  assert.doesNotMatch(JSON.stringify(app.browser.history.state), /hidden|notification|payload/);
  app.back();
  assert.deepEqual(app.returns.at(-1), { link: '/system/update', scroll: 0, search: false });
  again.dispose();
});

test('a layer guard cannot create a duplicate visit or prematurely restore a job notification', () => {
  let pending;
  const app = open('/system', {}, {
    listen: () => () => {},
    navigate(write) { pending = write; },
  });
  for (const href of ['/system', '/system/update']) {
    app.navigate(href, false, false, 'job-1');
    app.back(); // Pop the guard at the same URL before the queued write.
    assert.deepEqual(app.changes, []);
    pending();
  }
  assert.deepEqual(app.entries, ['/system', '/system/update']);
  app.browser.dispatchEvent(new Event('popstate'));
  assert.deepEqual(app.changes, ['/system/update']);
  assert.deepEqual(app.returns, []);
  app.back();
  assert.deepEqual(app.returns, [{ link: '/system/update', scroll: 0, search: false, notification: 'job-1' }]);
});

test('changing stock groups preserves the original link and does not duplicate the search origin', () => {
  const app = open('/drive');
  app.navigate('/system');
  app.navigate('/system/device');
  app.navigate('/system/device?group=network', true);
  app.navigate('/system/device?group=developer', false, true);
  app.navigate('/system/device?group=network', true);
  assert.deepEqual(app.entries, ['/drive', '/system', '/system/device?group=network']);
  app.up('/system');
  assert.equal(app.returns.at(-1).link, '/system/device');
  app.back();
  assert.deepEqual(app.entries, ['/drive']);
});

test('panels return to their launcher or replace a direct visit with the root', () => {
  for (const target of ['/settings?panel=fingerprint', '/settings?profiles=1', '/system?panel=info']) {
    const app = open('/logs');
    app.navigate(target, false, true);
    app.closePanel();
    assert.deepEqual(app.entries, ['/logs']);
    assert.equal(app.returns[0].search, true);
    const direct = open(target);
    direct.closePanel();
    assert.deepEqual(direct.entries, [target.split('?')[0]]);
  }
});

test('localized stock search, info and navigation resolve to the intended menu', () => {
  for (const group of deviceGroups) {
    const href = '/system/device?group=' + group.id;
    for (const labels of [stockKo, stockEn, stockZh]) {
      assert.ok(searchMenus(labels[group.title]).some(item => item.href === href));
    }
    const route = open(href).initial;
    assert.equal(route.href, href);
    assert.equal(parentMenu(currentMenu(route)).href, '/system');
  }
  for (const [focus, words] of [
    ['system-console', ['진단 보고서', 'System console', '诊断报告']],
    ['tmux-capture', ['tmux 캡처', 'tmux logs', 'tmux 日志']],
    ['time-sync', ['시간 동기화', 'Time sync', '时间同步']],
  ]) {
    const href = '/system/diagnostics?focus=' + focus;
    for (const word of words) assert.ok(searchMenus(word).some(item => item.href === href));
    assert.equal(parentMenu(currentMenu(open(href).initial)).href, '/system/diagnostics');
  }
  assert.equal(currentMenu(open('/system/diagnostics?focus=tmux-send').initial).href, '/system/diagnostics?focus=tmux-capture');
  const ssh = '/system/diagnostics?focus=ssh-keys';
  for (const query of ['SSH 키 관리', 'SSH keys', '管理 SSH 密钥', 'GitHub']) {
    assert.ok(searchMenus(query).some(item => item.href === ssh));
  }
  assert.equal(parentMenu(currentMenu(open(ssh).initial)).href, '/system/diagnostics');
  assert.equal(searchMenus('기기 정보')[0].href, '/system?panel=info');
  assert.equal(searchMenus('프로필')[0].href, '/settings?profiles=1');
  const system = open('/navigation?from=system');
  assert.equal(parentMenu(currentMenu(system.initial)).href, '/system/diagnostics');
  assert.equal(topMenu(system.initial).href, '/system');
  assert.equal(system.saved[key], '/system');
  assert.equal(parentMenu(currentMenu(open('/navigation').initial)).href, '/drive');
});

test('group, favorites and search use the same catalog children and preserve their return destinations', () => {
  const item = (en, detail_parent, search_only = false) => ({
    title: { en }, description: { en: '' }, default: 0, detail_parent, search_only,
  });
  const group = (id, items) => ({ id, labels: { en: id }, count: 1, sections: [{ items }] });
  const snapshot = {
    categories: [{ id: 'A', labels: { en: 'Category' }, groups: [
      group('main', ['Parent', 'Hidden', 'Secret']),
      group('more', ['Child', 'Child', 'Other']),
    ] }],
    items: {
      Parent: item('Turn control'), Child: item('Lane change', 'Parent'), Other: item('Other'),
      Secret: item('Search only', 'Parent', true), Unlisted: item('Unlisted', 'Parent'),
    },
    favorites: ['Parent', 'Parent', 'Hidden', 'Child', 'Unlisted', 'Secret'], values: { Child: 3 },
  };
  const page = href => settingsPage(snapshot, href, 'en');
  const rows = href => page(href).sections.flatMap(section => section.rows);
  const main = '/settings/A?group=main';
  const more = '/settings/A?group=more';
  const search = query => searchSettings(snapshot, query, 'en');
  assert.equal(rows('/settings')[0].name, undefined);
  assert.deepEqual(rows(favoritesHref).map(row => row.name), ['Parent', 'Child']);
  for (const base of [main, favoritesHref]) {
    const parent = rows(base)[0];
    assert.equal(parent.href, base + '&item=Parent');
    const href = (base === main ? more : base) + '&item=Child';
    assert.deepEqual(parent.children, [{ name: 'Child', title: 'Lane change', href }]);
    assert.deepEqual(rows(parent.href).map(row => [row.name, row.href, row.detail]), [['Child', href, '3']]);
    assert.equal(page(href).back.href, base === main ? parent.href : favoritesHref);
    assert.equal(page(parent.href).back.href, base);
    assert.ok(page(base + '&item=Hidden').unavailable);
  }
  assert.deepEqual(search('Lane change').map(row => row.href), [more + '&item=Child']);
  assert.deepEqual(search('Turn control')[0].children, rows(main)[0].children);
  assert.equal(page(search('Search only')[0].href).detail.name, 'Secret');
  assert.ok(page(main + '&item=Child').unavailable);
  assert.ok(page(favoritesHref + '&item=Unlisted').unavailable);
  snapshot.favorites = [];
  assert.equal(page(favoritesHref + '&item=Child').detail.name, 'Child');
});

test('missing settings destinations expose a return instead of silently previewing another group', () => {
  const group = { id: 'g', labels: { en: 'Group' }, count: 1, sections: [] };
  const snapshot = { categories: [{ id: 'A', labels: { en: 'Category' }, groups: [group] }] };
  for (const wide of [false, true]) {
    for (const href of ['/settings?group=__favorites', '/settings/B', '/settings/A?group=missing']) {
      const result = settingsPage(snapshot, href, 'en', wide);
      assert.equal(result.back.href, '/settings');
      assert.ok(result.unavailable && result.empty);
    }
    const child = settingsPage(snapshot, '/settings/A?group=g&item=gone', 'en', wide);
    assert.equal(child.back.href, '/settings/A?group=g');
  }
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
