import { createEffect, createMemo, createSignal } from 'solid-js';
import { apiJson, createMemory, supportsFeature, updateSetting, type Capabilities, type EditSource, type SettingsSnapshot, type paths } from '@carrot/protocol';
import { importLegacyUnits } from './importUnits';
import { createProfileTools } from './profiles';
import { createSettingsTools, validFavorites, type InLine } from './tools';
import type { SaveSetting, SaveUnit } from './edits';

const path = '/api/v1/settings/snapshot' satisfies keyof paths;
type Status = 'settingsLoading' | 'settingsFailed' | 'settingsUnsupported';

function validSnapshot(data: SettingsSnapshot) {
  const text = (v: SettingsSnapshot['items'][string]['title']) =>
    [v.ko, v.en, v.zh].every(s => typeof s === 'string');
  const validValue = (value: unknown) => typeof value === 'string' || Number.isSafeInteger(value);
  const validItem = (name: string) => {
    const item = data.items[name];
    return item && text(item.title) && text(item.description) && validValue(item.default)
      && Array.isArray(item.unit_sentinels)
      && (!item.options || [item.options.ko, item.options.en, item.options.zh]
        .every(list => Array.isArray(list) && list.every(label => typeof label === 'string')));
  };
  if (data.favorites !== undefined && !validFavorites(data.favorites)) return false;
  if (data.unit_indices !== undefined || data.unit_cycle !== undefined) {
    const { unit_cycle: cycle, unit_indices: units } = data;
    if (!Array.isArray(cycle) || cycle[0] !== 1
      || !cycle.every((v, i) => Number.isSafeInteger(v) && (!i || v > cycle[i - 1]))
      || !units || typeof units !== 'object' || Array.isArray(units)
      || !Object.entries(units).every(([name, index]) => validItem(name)
        && Number.isInteger(index) && index >= 0 && index < cycle.length)) return false;
  }
  if (data.profile && (typeof data.profile.id !== 'string' || typeof data.profile.name !== 'string'
    || typeof data.profile.matches !== 'boolean')) return false;
  if (data.history_restarted != null && !Number.isSafeInteger(data.history_restarted)) return false;
  if (data.versions !== undefined && (!data.versions || typeof data.versions !== 'object' || Array.isArray(data.versions)
    || !Object.entries(data.versions).every(([name, version]) => validItem(name)
      && typeof version === 'string' && !!version && validValue(data.values[name])
      && typeof data.values[name] === typeof data.items[name].default))) return false;
  return (typeof data.is_metric === 'boolean' || data.is_metric === null)
    && Object.values(data.values).every(validValue)
    && data.categories.every(c => text(c.labels) && c.groups.every(g => text(g.labels)
      && g.sections.every(s => (!s.labels || text(s.labels)) && s.items.every(validItem))));
}

type Edit = {
  name: string; value: number | string; version: string; source?: EditSource;
  done: (result: Awaited<ReturnType<SaveSetting>>) => void;
};

const first = (edits: Map<string, Edit>) => edits.values().next().value;

function outcome(edit: Edit, result: Awaited<ReturnType<typeof updateSetting>>, data?: SettingsSnapshot) {
  if (!data) return 'unknown';
  if (typeof result === 'string') return result;
  if (!data.versions?.[edit.name]) return 'unknown';
  if (data.versions[edit.name] !== result.version || data.values[edit.name] !== edit.value) return 'conflict';
  return result.history_failed ? 'historyFailed' : 'saved';
}

const memory = createMemory<SettingsSnapshot>();

// A new reading must not draw the rows again that did not change.
function reuse(old: SettingsSnapshot | undefined, next: SettingsSnapshot): SettingsSnapshot {
  if (!old) return next;
  const before = Object.entries(old);
  const kept = before.filter(([key, value]) => JSON.stringify(value) === JSON.stringify(next[key as keyof SettingsSnapshot]));
  return kept.length === before.length && kept.length === Object.keys(next).length ? old
    : { ...next, ...Object.fromEntries(kept) };
}

// One read per visit. Moving within settings or refining a search reuses that read.
// The next visit starts from the last one while it reads.
export function createSettingsSource(wanted: () => boolean) {
  const [capabilities, setCapabilities] = createSignal<Capabilities>();
  const [snapshot, setSnapshot] = createSignal<SettingsSnapshot>();
  const [status, setStatus] = createSignal<Status>();
  const active = createMemo(wanted);
  let visit: AbortController | undefined;
  // Writes and the reads that confirm them run one at a time. An older read must not cover a newer tap.
  let line: Promise<unknown> = Promise.resolve();
  const inLine: InLine = task => {
    const next = line.then(task);
    line = next.catch(() => undefined);
    return next;
  };
  const batches = new Set<Promise<unknown>>();

  async function catalog(signal?: AbortSignal, options: { timeoutMs?: number } = {}) {
    const data = await apiJson('get', path, { signal, ...options });
    signal?.throwIfAborted();
    if (!validSnapshot(data)) throw new Error('Invalid settings snapshot');
    return data;
  }

  async function sync(signal: AbortSignal, options?: { timeoutMs?: number }) {
    const mark = memory.mark();
    const data = await catalog(signal, options);
    if (!supportsFeature(capabilities(), 'update_setting')) delete data.versions;
    if (!supportsFeature(capabilities(), 'update_setting_unit')) {
      delete data.unit_indices;
      delete data.unit_cycle;
    } else if (!snapshot() && supportsFeature(capabilities(), 'import_setting_units')) {
      await importLegacyUnits(data, signal);
      signal.throwIfAborted();
    }
    if (!supportsFeature(capabilities(), 'set_setting_favorite')) delete data.can_customize;
    memory.keep(data, mark);
    setSnapshot(prev => reuse(prev, data));
    // A tap that is still waiting for its turn stays on the screen.
    for (const { name, value } of waiting.values()) show(name, value);
    for (const [name, index] of units) showUnit(name, index);
    setStatus(undefined);
    return data;
  }

  const profiles = createProfileTools(capabilities, snapshot,
    (signal, options) => inLine(() => sync(signal, options)), trackBatch);

  /** After a write, a failed reading leaves the page in place. The setting itself says that it is not confirmed. */
  async function read(controller: AbortController, afterWrite = false) {
    if (batches.size) await Promise.allSettled(batches);
    if (controller !== visit) return;
    try {
      return await sync(controller.signal);
    } catch {
      if (controller === visit && !(afterWrite && snapshot())) {
        setSnapshot(undefined);
        setStatus('settingsFailed');
      }
    }
  }
  const refresh = (controller: AbortController) => inLine(() => read(controller));

  createEffect(() => active() && capabilities(), features => {
    const kept = features ? memory.recall() : undefined;
    setSnapshot(kept);
    setStatus(undefined);
    if (!features) return;
    if (!supportsFeature(features, 'settings_snapshot')) {
      setStatus('settingsUnsupported');
      return;
    }
    const controller = visit = new AbortController();
    if (!kept) setStatus('settingsLoading');
    void refresh(controller);
    return () => {
      profiles.close();
      visit = undefined;
      controller.abort();
    };
  });

  const tools = createSettingsTools(capabilities, snapshot, inLine, {
    favorites: favorites => setSnapshot(prev => prev && { ...prev, favorites }),
    // A failed reading leaves the page as it is. The caller says so.
    async refresh() {
      if (batches.size) await Promise.allSettled(batches);
      return visit && await sync(visit.signal);
    },
  });

  const show = (name: string, value: number | string) =>
    setSnapshot(prev => prev && { ...prev, values: { ...prev.values, [name]: value } });
  // A tap shows at once. While a write is on its way, only the latest value of each setting waits.
  const waiting = new Map<string, Edit>();
  let sending = false;

  const save: SaveSetting = (name, value, version, source) => new Promise(done => {
    if (!visit || snapshot()?.versions?.[name] !== version) return done('failed');
    waiting.get(name)?.done('replaced');
    waiting.set(name, { name, value, version, source, done });
    show(name, value);
    if (sending) return;
    sending = true;
    void inLine(send);
  });

  async function send() {
    // The screen keeps the version it read. Follow it through our own confirmed writes.
    const renewed = new Map<string, string>();
    while (waiting.size) {
      const sent = new Map<string, { edit: Edit; result: Awaited<ReturnType<typeof updateSetting>> }>();
      for (let edit = first(waiting); edit; edit = first(waiting)) {
        const { name, value, source } = edit;
        waiting.delete(name);
        let version = edit.version;
        while (renewed.has(version)) version = renewed.get(version)!;
        const result = await updateSetting({ name, value, expected_version: version, source });
        if (typeof result !== 'string') {
          renewed.delete(result.version);
          renewed.set(version, result.version);
        }
        sent.get(name)?.edit.done('replaced');
        sent.set(name, { edit, result });
      }
      const data = visit && await read(visit, true);
      for (const { edit, result } of sent.values()) edit.done(outcome(edit, result, data));
    }
    sending = false;
  }

  const units = new Map<string, number>();
  const showUnit = (name: string, index: number) => setSnapshot(prev => {
    if (!prev?.unit_indices) return prev;
    const next = { ...prev.unit_indices };
    if (index) next[name] = index;
    else delete next[name];
    return { ...prev, unit_indices: next };
  });

  const saveUnit: SaveUnit = (name, index, expected) => {
    if (!visit || (snapshot()?.unit_indices?.[name] ?? 0) !== expected) return Promise.resolve(false);
    units.set(name, index);
    showUnit(name, index);
    return inLine(async () => {
      const saved = await apiJson('patch', '/api/v1/settings/unit', { body: { name, index, expected_index: expected } })
        .then(saved => saved?.name === name && saved.index === index, () => false);
      if (units.get(name) === index) units.delete(name);
      if (!saved && visit) {
        showUnit(name, expected);
        await read(visit, true);
      }
      return saved;
    });
  };
  function reload() {
    if (!visit) return;
    if (!snapshot()) setStatus('settingsLoading');
    void refresh(visit);
  }
  function trackBatch(request: Promise<unknown>, view?: AbortSignal) {
    batches.add(request);
    const done = () => batches.delete(request);
    void request.then(done, done);
    // Profiles verify in place unless their view closes. Backup may have an open search.
    if (view) view.addEventListener('abort', reload, { once: true });
    else reload();
  }
  return { capabilities, setCapabilities, known: () => !!memory.recall(), snapshot, status, save, saveUnit, tools, profiles, catalog, reload, trackBatch };
}
