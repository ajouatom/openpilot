import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import test from 'node:test';
import { labels } from '../apps/web/src/device/assistant/labels.ts';

const web = new URL('../../../web/', import.meta.url);
// These name a place in the installed web's menus. Here the page is somewhere else.
const moved = ['settings_required', 'tools_required', 'tools_started'];

test('the assistant says here what the installed web says, in every language', t => {
  const strings = {};
  globalThis.window = { CarrotTranslations: { register: (code, data) => { strings[code] = data.strings; } } };
  t.after(() => { delete globalThis.window; });
  for (const code of ['ko', 'en', 'zh']) {
    (0, eval)(readFileSync(new URL(`js/translations/${code}.js`, web), 'utf8'));
    const words = Object.entries(strings[code]).flatMap(([key, text]) =>
      key.startsWith('assistant_') ? [[key.slice('assistant_'.length), text]] : []);
    const own = labels[code === 'zh' ? 'zh-Hans' : code];
    assert.deepEqual(Object.keys(own).sort(), words.map(([key]) => key).sort(), code);
    for (const [key, text] of words) if (!moved.includes(key)) assert.equal(own[key], text, code + ' ' + key);
  }
});

test('a Tools panel opens in this web instead of behind the installed web\'s buttons', async t => {
  const opened = [];
  Object.assign(globalThis, {
    localStorage: { getItem: () => 'grant' }, document: { hidden: false },
    openAssistantPanel: async action => { opened.push(action); return 'opened'; },
  });
  t.after(() => { for (const name of ['localStorage', 'document', 'openAssistantPanel']) delete globalThis[name]; });
  t.mock.method(globalThis, 'fetch', async () => Response.json({ ok: true, status: 'open_requested', action: 'bluetooth' }));
  const { executeToolsCommand } = await import('../../../web/src/features/tools/assistant_tools.js');
  const id = 'a'.repeat(43);
  assert.deepEqual(await executeToolsCommand({ id, operation: 'open', action: 'bluetooth', expires_at: Date.now() + 9000 }),
    { id, result: { status: 'opened', action: 'bluetooth' } });
  assert.deepEqual(opened, ['bluetooth']);
});
