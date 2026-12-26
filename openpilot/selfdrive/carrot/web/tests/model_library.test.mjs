import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { renderLibrary } from '../src/features/tools/model_library.js';
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.dataset = {}; this.events = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute() {}
  showModal() { this.open = true; }
  close() { this.open = false; }
  addEventListener(name, callback) { this.events[name] = callback; }
  querySelector(tag) { return this.children.find(e => e.tag === tag) || this.children.map(e => e.querySelector?.(tag)).find(Boolean); }
}
function setupDocument() {
  const elements = new Map();
  for (const id of ['externalModelLibrary', 'modelLibraryDialog', 'modelLibraryEditor',
    'modelLibraryTitle', 'btnCloseModelLibrary', 'egpuModelCard', 'egpuModelState', 'egpuModelAmount']) {
    elements.set(id, new Element('div'));
  }
  elements.get('egpuModelCard').hidden = true;
  globalThis.document = { getElementById: id => elements.get(id), createElement: tag => new Element(tag) };
  return { root: elements.get('externalModelLibrary'), editor: elements.get('modelLibraryEditor'), elements };
}
const data = { effective: 'n16', selected: 'flip-flop', reboot_required: true, models: [
  { id: 'n16', name: 'N16 Nav', noo: true, hidden: false, protected: true, egpu_bytes: 100, jetson_bytes: null },
  { id: 'flip-flop', name: 'Flip Flop', noo: false, hidden: false, protected: true, egpu_bytes: 200, jetson_bytes: 300 },
] };
test('internal changes leave the shared selection alone and survive inventory refresh', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const library = { ...data, internal: 'CD210', internal_models: { cd210: 'CD210', scarab: 'Scarab' },
    internal_effective: 'cd210', internal_selected: 'cd210' };
  let finish;
  globalThis.postJson = async (_, body) => {
    assert.deepEqual(body, { action: 'select_internal', model: 'scarab' });
    return new Promise(resolve => { finish = resolve; });
  };
  renderLibrary(library);
  const selects = () => editor.children.filter(x => x.tag === 'label').map(x => x.querySelector('select'));
  const [external, local] = selects();
  local.value = 'scarab';
  const saving = local.events.change();
  renderLibrary({ ...library, models: [...library.models, { id: 'other' }] });
  assert.ok(external.disabled && local.disabled);
  assert.equal(selects()[1], local);
  finish({ library: { ...library, internal_selected: 'scarab' } });
  await saving;
  assert.deepEqual(selects().map(x => x.value), ['flip-flop', 'scarab']);
  assert.match(root.querySelector('p').textContent, /CD210 → Scarab/);
});
test('K-model Nav is an independent NOO internal choice', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  renderLibrary({ ...data, internal: 'CD210', internal_models: { cd210: 'CD210', 'k-model': 'K-model Nav' },
    internal_selected: 'k-model', internal_noo: ['k-model'] });
  const [external, local] = editor.children.filter(x => x.tag === 'label').map(x => x.querySelector('select'));
  assert.equal(local.value, 'k-model');
  assert.equal(external.value, 'flip-flop');
  assert.deepEqual(local.children.map(x => x.textContent), ['CD210', 'K-model Nav · NOO supported']);
});
test('model choice distinguishes current/pending/NOO and preserves in-flight choice across polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor, elements } = setupDocument();
  renderLibrary(data);
  const select = editor.querySelector('select');
  assert.equal(select.value, 'flip-flop');
  assert.deepEqual(select.children.map(x => x.value), ['n16', 'flip-flop']);
  assert.match(select.children[0].textContent, /NOO supported/);
  assert.match(select.children[1].textContent, /NOO not supported/);
  assert.match(root.querySelector('p').textContent, /This boot N16/);
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
  assert.equal(root.querySelector('select'), undefined);
  assert.equal(root.querySelector('button').textContent, 'Change model');
  assert.equal(root.children.length, 2);
  root.querySelector('button').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, true);
  elements.get('btnCloseModelLibrary').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, false);
  assert.equal(root.children.some(x => x.className === 'model-library__row'), false);
  select.value = 'n16';
  select.disabled = true;
  renderLibrary({ ...data, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select').value, 'n16');
  renderLibrary(data, true);
  assert.equal(editor.querySelector('select').value, 'flip-flop');
});

test('selection alone saves next boot and exposes no deletion action', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor, elements } = setupDocument();
  const calls = [];
  globalThis.postJson = async (url, body) => { calls.push({url, body}); return {library: {...data, selected: body.model}}; };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.deepEqual(calls, [{url: '/api/egpu/model/library', body: {action:'select',model:'n16'}}]);
  assert.equal(root.querySelector('button').textContent, 'Change model');
  assert.equal(editor.querySelector('select').value, 'n16');
});

test('failed selection restores the saved choice', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor, elements } = setupDocument();
  globalThis.postJson = async () => { throw new Error('offline'); };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.equal(editor.querySelector('select').value, 'flip-flop');
  assert.ok(!editor.querySelector('select').disabled);
});


test('status updates preserve the open dialog and focused selection across inventory polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor, elements } = setupDocument();
  const card = elements.get('egpuModelCard');
  card.hidden = false;
  card.dataset.state = 'downloading';
  elements.get('egpuModelState').textContent = 'Downloading';
  elements.get('egpuModelAmount').textContent = '25%';
  renderLibrary({ ...data, selected: 'n16', reboot_required: false });
  root.querySelector('button').events.click();
  const button = root.querySelector('button');
  const select = editor.querySelector('select');
  assert.equal(root.querySelector('p').textContent, 'Downloading · 25%');
  card.dataset.state = 'error';
  elements.get('egpuModelState').textContent = 'eGPU unavailable';
  elements.get('egpuModelAmount').textContent = '';
  renderLibrary({ ...data, selected: 'n16', reboot_required: false, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select'), select);
  assert.equal(root.querySelector('button'), button);
  assert.equal(elements.get('modelLibraryDialog').open, true);
  assert.equal(root.dataset.state, 'error');
  assert.equal(root.querySelector('p').textContent, 'eGPU unavailable');
});

test('warn before switching to v8, restore on cancel and mark the saved model', async t => {
  const old = { document: globalThis.document, window: globalThis.window, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const model = { id: 'springbock-noo-v8', name: 'Springbock NOO v8', noo: true };
  const library = { ...data, models: [...data.models, model] };
  const calls = [];
  let accept = false;
  globalThis.window = { confirm(message) {
    assert.match(message, /Caution.*Experimental Jetson.*parked/s);
    return accept;
  } };
  globalThis.postJson = async (_, body) => {
    calls.push(body);
    return { library: { ...library, selected: model.id } };
  };
  renderLibrary(library);
  const select = editor.querySelector('select');
  assert.match(select.children.at(-1).textContent, /⚠ Caution/);
  select.value = model.id;
  await select.events.change();
  assert.equal(select.value, data.selected);
  assert.deepEqual(calls, []);
  accept = true;
  select.value = model.id;
  await select.events.change();
  assert.deepEqual(calls, [{ action: 'select', model: model.id }]);
  assert.match(root.querySelector('strong').textContent, /⚠ Caution/);
  assert.ok(editor.children.some(e => e.textContent?.includes('Experimental Jetson')));
  assertModelCard(editor);
});

function assertModelCard(editor) {
  const metadata = JSON.parse(readFileSync(new URL('../../../modeld/parallax/heads/model_card.json', import.meta.url), 'utf8'));
  const card = editor.querySelector('details');
  assert.ok(card.querySelector('summary').textContent.includes(metadata.name + ' · ' + metadata.id));
  assert.deepEqual(metadata.sections.map(section => section.title), ['watch for']);
  assert.deepEqual(metadata.sections[0].items, ['May change lanes or turn by itself', 'Takes the exit from a wrong lane', 'Highway lane wander', 'Still does not stop for walkers']);
  assert.match(card.querySelector('summary').textContent, /Training changes/);
  assert.equal(card.children.length, 2);
  assert.match(card.children[1].textContent, /additional recent drives and driver takeovers/);
  assert.match(card.children[1].textContent, /Parallax without a map/);
  assert.ok(editor.children.some(e => e.textContent?.includes('wrong lane')));
  assert.ok(editor.children.some(e => e.textContent?.includes('pedestrians')));
}

test('show the card for standard Springbock only inside the model editor and clear it after switching', () => {
  const { root, editor } = setupDocument();
  const models = [...data.models, { id: 'springbock', name: 'Springbock', noo: false }];
  renderLibrary({ ...data, models, selected: 'springbock' });
  assertModelCard(editor);
  assert.equal(root.querySelector('details'), undefined);
  renderLibrary({ ...data, models });
  assert.equal(editor.querySelector('details'), undefined);
});


test('a saved selection is not rolled back when status is temporarily unavailable', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson, CarrotEgpuModel: globalThis.CarrotEgpuModel,
    showAppToast: globalThis.showAppToast };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const messages = [];
  let reads = 0;
  globalThis.CarrotEgpuModel = { refresh() { reads++; } };
  globalThis.showAppToast = message => messages.push(message);
  globalThis.postJson = async () => ({ ok: true, status_pending: true, library: null });
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.equal(editor.querySelector('select').value, 'n16');
  assert.equal(select.disabled, false);
  assert.equal(reads, 1);
  assert.match(messages[0], /saved.*checking/i);
});
