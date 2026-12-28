import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { createDeviceNavigation } from '../apps/web/src/device/navigation.ts';
import { descriptionLines, favoritesHref, searchSettings, settingsPage } from '../apps/web/src/device/settings/queries.ts';
import { sourceLabel } from '../apps/web/src/device/settings/historyLabels.ts';
import { currentMenu, parentMenu, submenu, topMenu } from '../apps/web/src/device/menus.ts';
import { searchMenus } from '../apps/web/src/device/search/menus.ts';
import { categoryIndex, createIndex, settingIndex } from '../apps/web/src/device/search/rank.ts';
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

test('the gear shift page and the car mode of Bluetooth keep their addresses', () => {
  const shift = '/system/diagnostics/shift';
  for (const [locale, term] of [['ko', '기어비'], ['en', 'gear shift'], ['zh-Hans', '虚拟换挡']]) {
    assert.ok(searchMenus(term, locale).some(item => item.href === shift), term);
  }
  assert.equal(parentMenu(currentMenu(open(shift).initial)).href, '/system/diagnostics');
  const car = '/system/diagnostics/bluetooth?mode=car';
  assert.equal(open(car).initial.href, car);
  assert.equal(currentMenu(open(car).initial).labelKey, 'bluetooth');
  assert.equal(open(car.replace('car', 'other')).initial.href, '/system/diagnostics/bluetooth');
});

test('the server answers the address of every menu, so a reload stays on the page', () => {
  const pages = readFileSync(new URL('../../crates/server/src/http/static_files.rs', import.meta.url), 'utf8');
  const walk = menu => [menu, ...submenu(menu).flatMap(walk)];
  const paths = walk({ href: '/system' }).map(menu => menu.href.split('?')[0]);
  assert.ok(paths.includes('/system/diagnostics/shift'));
  for (const path of paths) assert.ok(pages.includes(`"${path}"`), path);
});

test('the steering summary is found next to the backups', () => {
  for (const [locale, term] of [['ko', '조향 연구 요약'], ['en', 'steering summary'], ['zh-Hans', '转向研究摘要']]) {
    assert.ok(searchMenus(term, locale).some(item => item.href === '/system/backup'), term);
  }
});

test('terminal remains searchable by its localized menu title', () => {
  for (const term of ['터미널', 'Terminal', '终端']) {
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
    ['/', '/settings'], ['/index.html#/drive', '/drive'], ['/drive?panel=layout&demo=1', '/drive?panel=layout'],
    ['/drive?panel=other', '/drive'], ['/#carrot', '/drive'],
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
    ['/drive?panel=destination&session=secret', '/drive?panel=destination'], ['/drive?panel=billing', '/drive?panel=billing'],
    ['/drive?panel=destination.evil', '/drive'],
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

test('the header leads to the parent list and consumes the visit that came from it, including after reload', () => {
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
  assert.equal(again.initial.href, '/system/device?group=developer');
  again.back('/system');
  assert.deepEqual(app.entries, ['/drive', '/system']);
  const direct = open('/system/update/git');
  direct.up('/system/update');
  direct.up('/system');
  assert.deepEqual(direct.entries, ['/system']);
});

test('a screen reached from search still has its own list above it, and Back returns to the search', () => {
  const app = open('/drive');
  app.browser.scrollY = 145;
  app.navigate('/system/update/git', false, true);
  app.up('/system/update');
  assert.deepEqual(app.entries, ['/drive', '/system/update/git', '/system/update']);
  assert.deepEqual(app.returns, []);
  app.back();
  app.back();
  assert.deepEqual(app.returns, [
    { link: '/system/update', scroll: 0, search: false },
    { link: '/system/update/git', scroll: 145, search: true },
  ]);
});

test('navigation rejects external targets and drops malformed or foreign visit data on reload', () => {
  const app = open('/drive');
  app.navigate('//other.invalid/system/update');
  app.navigate('https://other.invalid/system/update');
  assert.deepEqual(app.entries, ['/drive']);
  app.navigate('/system/update');
  app.dispose();
  Object.assign(app.browser.history.state.cwVisit, { payload: 'hidden' });
  const again = createDeviceNavigation({ listen: () => () => {}, navigate: fn => fn() },
    (_, restore) => { if (restore) app.returns.push(restore); }, app.browser);
  again.navigate('/system/update/git', true);
  assert.doesNotMatch(JSON.stringify(app.browser.history.state), /hidden|payload/);
  app.back();
  assert.deepEqual(app.returns.at(-1), { link: '/system/update', scroll: 0, search: false });
  again.dispose();
});

test('a layer guard cannot create a duplicate visit or restore focus early', () => {
  let pending;
  const app = open('/system', {}, {
    listen: () => () => {},
    navigate(write) { pending = write; },
  });
  for (const href of ['/system', '/system/update']) {
    app.navigate(href);
    app.back(); // Pop the guard at the same URL before the queued write.
    assert.deepEqual(app.changes, []);
    pending();
  }
  assert.deepEqual(app.entries, ['/system', '/system/update']);
  app.browser.dispatchEvent(new Event('popstate'));
  assert.deepEqual(app.changes, ['/system/update']);
  assert.deepEqual(app.returns, []);
  app.back();
  assert.deepEqual(app.returns, [{ link: '/system/update', scroll: 0, search: false }]);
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

test('the vehicle picker is a panel over the system home', () => {
  const app = open('/system');
  app.navigate('/system/vehicle');
  assert.deepEqual(app.entries, ['/system', '/system/vehicle']);
  app.closePanel();
  assert.deepEqual(app.entries, ['/system']);
  assert.equal(app.returns.at(-1).link, '/system/vehicle');
  const direct = open('/system/vehicle');
  direct.closePanel();
  assert.deepEqual(direct.entries, ['/system']);
});

test('a closed panel leaves its own page behind it, wherever it was opened from', () => {
  for (const target of ['/settings?panel=fingerprint', '/settings?profiles=1', '/system?panel=info']) {
    const app = open('/logs');
    app.navigate(target, false, true);
    app.closePanel();
    assert.deepEqual(app.entries, ['/logs', target.split('?')[0]]);
    app.back();
    assert.equal(app.returns[0].search, true);
    const direct = open(target);
    direct.closePanel();
    assert.deepEqual(direct.entries, [target.split('?')[0]]);
  }
});

test('closing a setting returns to its list, while Back keeps the page it came from', () => {
  const list = '/settings/ATC?group=ATC_VNAVI';
  const inside = open(list);
  inside.navigate(list + '&item=Speed');
  inside.navigate(list + '&item=Related', true);
  inside.closePanel();
  assert.deepEqual(inside.entries, [list]);
  const found = open('/system');
  found.navigate(list + '&item=Speed', false, true);
  found.closePanel();
  assert.deepEqual(found.entries, ['/system', list]);
  found.back();
  assert.deepEqual(found.entries, ['/system']);
  const direct = open('/settings?profile=night&item=Speed');
  direct.closePanel();
  assert.deepEqual(direct.entries, ['/settings?profile=night']);
  assert.equal(open('/settings?group=__favorites&profile=night').initial.href, '/settings?group=__favorites');
});

test('numbered choices written in a sentence become separate lines', () => {
  const lines = ko => descriptionLines({ description: { ko, en: '', zh: '' } }, 'ko');
  assert.deepEqual(lines('방식 선택. 0: 사용 안 함 1: 깜빡이 2: 자동'), ['방식 선택.', '0: 사용 안 함', '1: 깜빡이', '2: 자동']);
  assert.deepEqual(lines('0: 사용 안 함'), ['0: 사용 안 함']);
  assert.deepEqual(lines(''), []);
});

test('every recorded source has a name and an unknown one is not hidden', () => {
  for (const locale of ['ko', 'en', 'zh-Hans']) {
    const named = ['web_ui', 'device', 'profile', 'voice_assistant', 'restore', 'reset_defaults', 'intro', 'undo', 'popular']
      .map(source => sourceLabel(source, locale));
    assert.equal(new Set(named).size, named.length);
    assert.ok(!named.includes(sourceLabel('unknown', locale)));
    assert.equal(sourceLabel('later_version', locale), sourceLabel('unknown', locale));
  }
});

test('localized stock search, info and navigation resolve to the intended menu', () => {
  for (const group of deviceGroups) {
    const href = '/system/device?group=' + group.id;
    for (const labels of [stockKo, stockEn, stockZh]) {
      const found = searchMenus(labels[group.title]).map(item => item.href);
      assert.ok(found.includes(group === deviceGroups[0] ? '/system/device' : href), group.id);
    }
    const route = open(href).initial;
    assert.equal(route.href, href);
    assert.equal(parentMenu(currentMenu(route)).href, '/system');
  }
  for (const [focus, words] of [
    ['ssh-keys', ['SSH 키', 'SSH keys', 'SSH 密钥', 'GitHub']],
    ['mapbox-token', ['Mapbox 토큰', 'Mapbox token', 'Mapbox 令牌']],
    ['upload', ['업로드 서버', 'Upload server', '上传服务器']],
    ['tmux', ['tmux 로그', 'tmux log', 'tmux 日志']],
  ]) {
    const href = '/system/diagnostics?focus=' + focus;
    for (const word of words) assert.ok(searchMenus(word).some(item => item.href === href));
    // The row opens in place, so its page stays diagnostics and Back leaves for the system page.
    const { initial } = open(href);
    assert.equal(initial.href, href);
    assert.equal(currentMenu(initial).href, '/system/diagnostics');
    assert.equal(parentMenu(currentMenu(initial)).href, '/system');
  }
  assert.equal(open('/system/diagnostics?focus=unknown').initial.href, '/system/diagnostics');
  assert.equal(searchMenus('기기 정보')[0].href, '/system?panel=info');
  assert.equal(searchMenus('프로필')[0].href, '/settings?profiles=1');
  for (const query of ['목적지', 'Destination', '目的地', 'Mapbox', 'Carrot 내비게이션']) {
    const found = searchMenus(query).map(item => item.href);
    assert.ok(found.includes('/drive?panel=destination'), query);
    // One entry for the popup. The direct pages stay reachable by address only.
    assert.ok(!found.some(href => href.startsWith('/navigation')), query);
  }
  // Tasks and everyday words lead to the screen that holds them.
  for (const [query, href] of [['네비', '/drive?panel=destination'], ['페어링', '/system/diagnostics/bluetooth'],
    ['핑거프린트', '/system/vehicle'], ['tmux', '/system/diagnostics'], ['재빌드', '/system/danger'], ['녹화', '/drive']]) {
    assert.ok(searchMenus(query).some(item => item.href === href), query);
  }
  assert.equal(searchMenus('자동 업데이트')[0].href, '/system/update');
  const system = open('/navigation?from=system');
  assert.equal(parentMenu(currentMenu(system.initial)).href, '/system/diagnostics');
  assert.equal(topMenu(system.initial).href, '/drive');
  assert.equal(system.saved[key], '/drive');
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
    assert.deepEqual(parent.children, [{ name: 'Child', title: 'Lane change', href: more + '&item=Child' }]);
    assert.equal(page(parent.href).group, base);
    assert.equal(page(parent.href).back.href, '/settings');
    assert.equal(page(base + '&item=Child').detail.name, 'Child', 'a related setting opens over the current list');
    assert.ok(page(base + '&item=Hidden').unavailable);
  }
  assert.deepEqual(search('Lane change').map(row => row.href), [more + '&item=Child']);
  assert.deepEqual(search('Turn control')[0].children, rows(main)[0].children);
  assert.equal(page(search('Search only')[0].href).detail.name, 'Secret');
  assert.ok(page(favoritesHref + '&item=Unlisted').unavailable);
  snapshot.favorites = [];
  assert.equal(page(favoritesHref + '&item=Child').detail.name, 'Child');
});

test('search ranks names before details and finds Korean names by initials or without spaces', () => {
  const find = createIndex([
    { href: '/a', title: '고급 업데이트' }, { href: '/b', title: '백업', detail: '업데이트 전에 저장' },
    { href: '/c', title: '업데이트 기록' }, { href: '/d', title: '업데이트' },
  ]);
  assert.deepEqual(find(' 업데이트 ').map(item => item.href), ['/d', '/c', '/a', '/b']);
  assert.deepEqual(find('업데이트기록').map(item => item.href), ['/c']);
  assert.deepEqual(find(' '), []);
  const text = ko => ({ ko, en: ko, zh: ko });
  const item = (title, description) => ({ title: text(title), description: text(description), default: 0, choices: { ko: [], en: [], zh: [] } });
  const snapshot = {
    categories: [{ id: 'DRIVING', labels: text('주행 제어'), groups: [
      { id: 'LANE', labels: text('차로'), count: 2, sections: [{ items: ['LaneChange', 'Speed'] }] },
      { id: 'EMPTY', labels: text('비어 있음'), count: 0, sections: [] },
    ] }],
    items: { LaneChange: item('차선 변경', ''), Speed: item('속도', '차선 변경 중 속도') }, values: { LaneChange: 0, Speed: 37 },
  };
  const settings = settingIndex(snapshot, 'ko');
  for (const [query, name] of [['차선 변경', 'LaneChange'], ['차선변경', 'LaneChange'], ['ㅅㄷ', 'Speed']]) {
    assert.equal(settings(query)[0].href.split('item=')[1], name, query);
  }
  assert.deepEqual(settings('차선 변경').map(row => row.title), ['차선 변경', '속도']);
  assert.deepEqual(settings('37').map(row => row.title), ['속도'], 'the value on screen is searchable');
  const categories = categoryIndex(snapshot, 'ko', count => count + '개');
  assert.deepEqual(categories('주행')[0], { title: '주행 제어', href: '/settings/DRIVING?group=LANE', value: '2개' });
  assert.deepEqual(categories('비어'), []);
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
    assert.equal(child.back.href, '/settings');
    assert.ok(child.unavailable);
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
