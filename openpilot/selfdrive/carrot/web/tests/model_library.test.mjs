import assert from 'node:assert/strict';
import test from 'node:test';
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
  { id: 'flip-flop', name: 'Flip Flop', noo: false, hidden: false, protected: true, egpu_bytes: 200, jetson_bytes: 300, jetson_sha256: 'f'.repeat(64) },
] };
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
  assert.match(root.querySelector('p').textContent, /eGPU this boot N16/);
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

test('shows the model a Jetlink host runs or prepares and the pick sent to it', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor } = setupDocument();
  const host = { sha256: 'f'.repeat(64), preparation: null };
  renderLibrary({ ...data, app_pick: { model: 'n16' } }, true, host);
  const lines = editor.children.map(x => x.textContent || '');
  assert.ok(lines.some(x => x === 'Jetlink host running: Flip Flop · NOO not supported'));
  assert.ok(lines.some(x => x === 'Sent to Jetlink host: N16 Nav'));
  renderLibrary(data, true, { ...host, preparation: { stage: 'upload', fraction: 0.5, message: 'Uploading' } });
  assert.ok(editor.children.some(x => x.textContent === 'Jetlink host preparing: Flip Flop · NOO not supported · Uploading · 50%'));
  // A phone or tablet switches while parked: its state shows without opening the dialog.
  renderLibrary({ ...data, reboot_required: false }, true, host);
  assert.equal(root.querySelector('p').textContent, 'Internal model: CD210 · Jetlink host running: Flip Flop · NOO not supported');
});

test('internal model choice lists CD210 and Cheddar and saves with the internal action', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const internal_model = { selected: 'cd210', models: [{ id: 'cd210', name: 'CD210' }, { id: 'cheddar', name: 'Cheddar' }] };
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push([url, body]);
    return { library: { ...data, internal_model: { ...internal_model, selected: body.model } } };
  };
  renderLibrary({ ...data, reboot_required: false, internal_model });
  const internal = editor.querySelector('select');
  assert.deepEqual(internal.children.map(x => x.value), ['cd210', 'cheddar']);
  assert.equal(internal.value, 'cd210');
  assert.match(root.querySelector('p').textContent, /^Internal model: CD210/);
  internal.value = 'cheddar';
  await internal.events.change();
  assert.deepEqual(calls, [['/api/egpu/model/library', { action: 'internal', model: 'cheddar' }]]);
  assert.equal(editor.querySelector('select').value, 'cheddar');
  assert.match(root.querySelector('p').textContent, /Internal model: Cheddar/);
  assert.equal(editor.dataset.busy, undefined);
});

test('internal model shows what the last drive ran, including a Cheddar load failure', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const models = [{ id: 'cd210', name: 'CD210' }, { id: 'cheddar', name: 'Cheddar' }];
  const texts = editor => editor.children.filter(e => e.tag === 'p').map(e => e.textContent);
  let { root, editor } = setupDocument();
  renderLibrary({ ...data, reboot_required: false, internal_model: { selected: 'cheddar', models,
    last: { selected: 'cheddar', running: 'cd210', error: 'model files: missing' } } });
  assert.match(root.querySelector('p').textContent, /^Internal model: CD210 · Cheddar failed/);
  assert.ok(texts(editor).includes('Last drive ran: CD210 · Cheddar could not be loaded; the drive ran on CD210 (model files: missing)'));
  ({ root, editor } = setupDocument());
  renderLibrary({ ...data, reboot_required: false, internal_model: { selected: 'cheddar', models,
    last: { selected: 'cheddar', running: 'cheddar', error: null } } });
  assert.match(root.querySelector('p').textContent, /^Internal model: Cheddar/);
  assert.ok(texts(editor).includes('Last drive ran: Cheddar'));
  ({ root, editor } = setupDocument());
  renderLibrary({ ...data, reboot_required: false, internal_model: { selected: 'cheddar', models,
    last: { selected: 'cd210', running: 'cd210', error: null } } });
  assert.ok(texts(editor).includes('Last drive ran: CD210 · Cheddar applies at the next ignition'));
});

test('internal model choices include POPv2 and an uninstalled model is not selectable', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor } = setupDocument();
  const models = [{ id: 'cd210', name: 'CD210', available: true }, { id: 'cheddar', name: 'Cheddar', available: false },
    { id: 'popv2', name: 'POPv2', available: true }];
  renderLibrary({ ...data, reboot_required: false, internal_model: { selected: 'popv2', models,
    last: { selected: 'popv2', running: 'cd210', error: 'model files: missing' } } });
  const select = editor.querySelector('select');
  assert.deepEqual(select.children.map(x => x.value), ['cd210', 'cheddar', 'popv2']);
  assert.equal(select.children[1].disabled, true);
  assert.match(select.children[1].textContent, /not installed/);
  assert.match(root.querySelector('p').textContent, /^Internal model: CD210 · POPv2 failed/);
});

test('Scarab requires a QCOM package, saves only the internal pick and reports CD210 fallback', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const scarab = { id: 'scarab', name: 'Scarab 1.0', available: false, noo: false, blocked_reason: 'scarab_qcom_unavailable' };
  const internal = { selected: 'cd210', models: [{ id: 'cd210', name: 'CD210', available: true }, scarab],
    last: { selected: 'cd210', running: 'cd210' } };
  const library = { ...data, reboot_required: false, internal_model: internal, models: [...data.models, scarab],
    orin_model: 'springbok-1-0', orin_models: [{ id: 'springbok-1-0', name: 'Springbok 1.0', available: true }, scarab] };
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push(body);
    internal.selected = body.model;
    return { library };
  };
  const select = () => editor.querySelector('select');
  const summary = () => root.querySelector('p').textContent;
  const lines = () => editor.children.map(e => e.textContent).join(' ');
  renderLibrary(library);
  assert.equal(select().children[1].disabled, true);
  assert.match(select().children[1].textContent, /Scarab 1.0 · NOO not supported .*QCOM package missing or invalid/);
  select().value = 'scarab';
  await select().events.change();
  assert.equal(select().value, 'cd210');
  assert.deepEqual(calls, []);
  Object.assign(scarab, { available: true, blocked_reason: null });
  renderLibrary(library);
  select().value = 'scarab';
  await select().events.change();
  assert.deepEqual(calls, [{ action: 'internal', model: 'scarab' }]);
  assert.match(summary(), /CD210 · Scarab 1.0 applies at the next ignition/);
  const external = editor.children.filter(e => e.tag === 'label').slice(1).map(e => e.children[0]);
  assert.deepEqual(external.map(e => e.value), ['flip-flop', 'springbok-1-0']);
  assert.ok(external.every(e => !e.children.some(option => option.value === 'scarab')));
  internal.last = { selected: 'scarab', running: 'scarab' };
  renderLibrary(library);
  assert.match(lines(), /Last drive ran: Scarab 1.0/);
  internal.last = { selected: 'scarab', running: 'cd210', error: 'load failed' };
  renderLibrary(library);
  assert.match(summary(), /CD210 · Scarab 1.0 failed/);
  assert.match(lines(), /Last drive ran: CD210 · Scarab 1.0 could not be loaded/);
});

test('Orin trial selection and rollback use the dedicated host preference', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const calls = [];
  globalThis.postJson = async (_url, body) => {
    calls.push(body);
    return { library: { ...data, orin_model: body.model } };
  };
  const selector = () => editor.children.find(e => e.tag === 'label' && e.textContent.includes('Orin USB')).children[0];
  renderLibrary({ ...data, orin_model: 'default' });
  for (const id of ['n16-kr-v8', 'n16', 'default']) {
    const select = selector();
    select.value = id;
    await select.events.change();
    assert.equal(selector().value, id);
  }
  assert.deepEqual(calls, ['n16-kr-v8', 'n16', 'default'].map(model => ({ action: 'orin', model })));
});

test('USB selection updates immediately while the host still serves the old model', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const library = { ...data, orin_model: 'n16', app_pick: { model: 'n16' } };
  const host = { state: 'ready', severity: 'ok', sha256: '01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a' };
  globalThis.postJson = async (_url, body) => ({ library: { ...library, orin_model: body.model } });
  renderLibrary(library, true, host);
  const select = editor.children.find(e => e.tag === 'label' && e.textContent.includes('Orin USB')).children[0];
  select.value = 'n16-kr-v8';
  await select.events.change();
  const lines = () => editor.children.map(e => e.textContent);
  assert.ok(lines().includes('Sent to Jetlink host: N16 KR v8 · waiting for reconnect'));
  assert.ok(lines().includes('Jetlink host running: N16 Nav · NOO supported'));
  assert.ok(!lines().includes('Sent to Jetlink host: N16 Nav'));
  renderLibrary({ ...library, orin_model: 'n16-kr-v8' }, false, {
    ...host, sha256: '82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e',
  });
  assert.ok(lines().includes('Sent to Jetlink host: N16 KR v8'));
});

test('T6w5 is selectable only via Orin USB after its engine is ready', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const id = 'n16-kr-t6w5';
  const name = 'N16 KR T6w5';
  const sha256 = '2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a';
  const library = { ...data, orin_model: 'n16-kr-v8',
    orin_models: [
      { id: 'n16-kr-v8', name: 'N16 KR v8', available: true },
      { id, name, sha256, available: false, blocked_reason: 'orin_engine_unavailable' },
    ],
    internal_model: { selected: 'cd210', models: [
      { id: 'cd210', name: 'CD210', available: true },
      { id: 'dtr6', name: 'DTR6', available: true },
    ] },
  };
  const calls = [];
  globalThis.postJson = async (_url, body) => {
    calls.push(body);
    if (body.action === 'orin') library.orin_model = body.model;
    return { library };
  };
  const internal = () => editor.querySelector('select');
  const orin = () => editor.children.find(e => e.tag === 'label' && e.textContent.includes('Orin USB')).children[0];
  renderLibrary(library);
  assert.deepEqual(internal().children.map(option => option.value), ['cd210', 'dtr6']);
  assert.equal(orin().children[1].disabled, true);
  assert.match(orin().children[1].textContent, /Prepared engine unavailable/);
  for (const select of [internal(), orin()]) {
    select.value = id;
    await select.events.change();
  }
  assert.deepEqual(calls, []);
  assert.equal(orin().value, 'n16-kr-v8');
  assert.equal(internal().value, 'cd210');

  library.orin_models[1] = { id, name, sha256, available: true };
  renderLibrary(library);
  assert.equal(orin().children[1].disabled, false);
  orin().value = id;
  await orin().events.change();
  assert.deepEqual(calls, [{ action: 'orin', model: id }]);
  assert.equal(orin().value, id);
  assert.equal(internal().value, 'cd210');
  assert.ok(editor.children.some(e => e.textContent.includes(`${name} · waiting for reconnect`)));
  assert.ok(editor.children.some(e => e.textContent.includes('only through Jetson USB')));
  assert.ok(editor.children.some(e => e.textContent.includes('NOO mode 2')));

  orin().value = 'n16-kr-v8';
  await orin().events.change();
  assert.deepEqual(calls[1], { action: 'orin', model: 'n16-kr-v8' });
  assert.equal(internal().value, 'cd210');
  assert.equal(orin().value, 'n16-kr-v8');
});

test('Springbok is Orin-only and shows NOO and the reason selection is blocked', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson, showAppToast: globalThis.showAppToast };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const id = 'springbok-1-0';
  const sha256 = '833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432';
  const candidate = { id, name: 'Springbok 1.0', sha256, noo: false, available: true };
  const library = { ...data, orin_model: 'n16-kr-t6w5',
    models: [...data.models, candidate],
    orin_models: [{ id: 'n16-kr-t6w5', name: 'N16 KR T6w5', available: true }, candidate],
    internal_model: { selected: 'cd210', models: [{ id: 'cd210', name: 'CD210', available: true }, candidate] },
  };
  const calls = [];
  const toasts = [];
  let failure;
  globalThis.showAppToast = message => toasts.push(message);
  globalThis.postJson = async (url, body) => {
    calls.push([url, body]);
    if (failure) throw Object.assign(new Error('Conflict'), { payload: { error: failure } });
    library.orin_model = body.model;
    return { library };
  };
  const selector = title => editor.children.find(e => e.tag === 'label' && e.textContent.includes(title)).children[0];
  const orin = () => selector('Orin USB');
  const lines = () => editor.children.map(e => e.textContent).join(' ');
  renderLibrary(library);
  for (const select of [selector('Internal model'), selector('Model')]) {
    assert.ok(!select.children.some(option => option.value === id));
    select.value = id;
    await select.events.change();
    assert.notEqual(select.value, id);
  }
  for (const [blocked_reason, reason] of [
    ['orin_park_required', /Park, stop and disengage/],
    ['orin_engine_unavailable', /Prepared engine unavailable/],
    ['orin_engine_rejected', /failed verification/],
    ['orin_warmup_failed', /Springbok initial inference failed/],
    ['orin_engine_timeout', /preparation timed out/],
    ['orin_engine_error', /preparation error/],
    ['orin_contract_unverified', /contract unverified/],
  ]) {
    library.orin_models[1] = { ...candidate, available: false, blocked_reason };
    renderLibrary(library);
    assert.equal(orin().children[1].disabled, true);
    assert.match(orin().children[1].textContent, /Springbok 1.0 · NOO not supported/);
    assert.match(orin().children[1].textContent, reason);
    orin().value = id;
    await orin().events.change();
    assert.equal(orin().value, 'n16-kr-t6w5');
  }
  assert.deepEqual(calls, []);
  library.orin_models[1] = candidate;
  renderLibrary(library);
  assert.equal(orin().children[1].disabled, false);
  assert.equal(orin().children[1].textContent, 'Springbok 1.0 · NOO not supported');
  failure = 'orin_park_required';
  orin().value = id;
  await orin().events.change();
  assert.match(toasts.at(-1), /Park, stop and disengage/);
  assert.equal(orin().value, 'n16-kr-t6w5');
  failure = null;
  orin().value = id;
  await orin().events.change();
  assert.deepEqual(calls.at(-1), ['/api/egpu/model/library', { action: 'orin', model: id }]);
  assert.match(lines(), /Saved Jetson choice: Springbok 1.0 · waiting for reconnect/);
  assert.match(lines(), /NOO not supported/);

  const host = { state: 'ready', transport: 'usb', sha256 };
  for (const change of [{ transport: 'tcp' }, { sha256: 'f'.repeat(64) }, { severity: 'error' }, { state: 'loading' }]) {
    renderLibrary(library, false, { ...host, ...change });
    assert.match(lines(), /waiting for reconnect/);
    assert.doesNotMatch(lines(), /Jetlink host running: Springbok/);
  }
  assert.match(lines(), /Jetlink host preparing: Springbok/);
  library.orin_models[1] = { ...candidate, available: false, blocked_reason: 'orin_park_required' };
  renderLibrary(library, false, { ...host, sha256: sha256.toUpperCase() });
  assert.equal(orin().children[1].disabled, true);
  assert.doesNotMatch(lines(), /waiting for reconnect|Park, stop and disengage/);
  assert.match(lines(), /Jetlink host running: Springbok 1.0 · NOO not supported/);
  orin().value = 'n16-kr-t6w5';
  await orin().events.change();
  assert.equal(orin().value, 'n16-kr-t6w5');
  assert.deepEqual(calls.at(-1), ['/api/egpu/model/library', { action: 'orin', model: 'n16-kr-t6w5' }]);
});

test('LS2 preparation preserves V8 until a parked manual selection and a ready USB session', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson, showAppToast: globalThis.showAppToast };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const id = 'ls2-nav-v2-a0';
  const sha256 = '27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7';
  const ls2 = { id, name: 'LS2 Nav v2 A0', sha256, noo: true, available: false };
  const library = { ...data, orin_model: 'n16-kr-v8', models: [...data.models, ls2],
    orin_models: [{ id: 'n16-kr-v8', name: 'N16 KR v8' }, ls2],
    internal_model: { selected: 'cd210', models: [{ id: 'cd210', name: 'CD210' }, ls2] },
  };
  const calls = [];
  let toast;
  let parked = false;
  globalThis.showAppToast = message => { toast = message; };
  globalThis.postJson = async (url, body) => {
    calls.push(body);
    if (!parked) throw Object.assign(new Error('Conflict'), { payload: { error: 'orin_park_required' } });
    library.orin_model = body.model;
    return { library };
  };
  const selector = title => editor.children.find(e => e.tag === 'label' && e.textContent.includes(title)).children[0];
  const orin = () => selector('Orin USB');
  const lines = () => editor.children.map(e => e.textContent).join(' ');
  for (const [stage, message] of [[null, /automatically/], ['downloading', /Downloading/],
    ['uploading', /Transferring/], ['building', /Building/], ['failed', /Preparation failed/]]) {
    ls2.stage = stage;
    renderLibrary(library);
    assert.match(lines(), message);
    assert.equal(orin().children[1].disabled, true);
    orin().value = id;
    await orin().events.change();
    assert.equal(orin().value, 'n16-kr-v8');
  }
  Object.assign(ls2, { stage: 'cached', can_verify: true });
  renderLibrary(library);
  assert.match(lines(), /still need verification/);
  assert.doesNotMatch(lines(), /Select manually/);
  assert.equal(orin().children[1].disabled, true);
  await editor.querySelector('button').events.click();
  assert.deepEqual(calls.pop(), { action: 'verify_ls2', model: id });
  assert.equal(orin().value, 'n16-kr-v8');
  Object.assign(ls2, { stage: 'failed', can_verify: false });
  ls2.preparation_error = 'orin_download_failed';
  renderLibrary(library);
  assert.match(lines(), /download or verification failed/);
  ls2.preparation_error = 'orin_cache_full';
  ls2.blocked_reason = 'orin_engine_unavailable';
  renderLibrary(library);
  assert.match(lines(), /Automatic installation stopped.*6 or more engines/);
  assert.equal(orin().children[1].disabled, true);
  assert.equal(orin().value, 'n16-kr-v8');
  Object.assign(ls2, { available: true, blocked_reason: null, preparation_error: 'orin_warmup_failed' });
  renderLibrary(library);
  assert.match(lines(), /Initial inference failed/);
  Object.assign(ls2, { stage: 'ready', preparation_error: null });
  renderLibrary(library);
  assert.match(lines(), /Select manually/);
  for (const select of [selector('Internal model'), selector('Model')]) {
    assert.ok(!select.children.some(option => option.value === id));
    select.value = id;
    await select.events.change();
  }
  assert.deepEqual(calls, []);
  assert.equal(orin().children[1].disabled, false);
  orin().value = id;
  await orin().events.change();
  assert.match(toast, /Park, stop/);
  assert.equal(orin().value, 'n16-kr-v8');
  parked = true;
  orin().value = id;
  await orin().events.change();
  assert.deepEqual(calls.at(-1), { action: 'orin', model: id });
  assert.match(lines(), /Saved Jetson choice: LS2 Nav v2 A0 · waiting for reconnect/);
  const host = { state: 'ready', transport: 'usb', sha256 };
  for (const change of [{ transport: 'tcp' }, { severity: 'error' }, { state: 'loading' }, { sha256: 'f'.repeat(64) }]) {
    renderLibrary(library, false, { ...host, ...change });
    assert.match(lines(), /waiting for reconnect/);
    assert.doesNotMatch(lines(), /Jetlink host running: LS2/);
  }
  renderLibrary(library, false, host);
  assert.doesNotMatch(lines(), /waiting for reconnect/);
  assert.match(lines(), /Jetlink host running: LS2 Nav v2 A0 · NOO supported/);
  Object.assign(ls2, { stage: 'failed', preparation_error: 'orin_warmup_failed' });
  renderLibrary(library);
  assert.match(lines(), /Initial inference failed/);
  assert.doesNotMatch(lines(), /waiting for reconnect/);
  const count = calls.length;
  await editor.querySelector('button').events.click();
  assert.equal(calls.length, count + 1);
  assert.deepEqual(calls.at(-1), { action: 'orin', model: id });
  ls2.available = false;
  renderLibrary(library);
  assert.equal(editor.querySelector('button'), undefined);
});
