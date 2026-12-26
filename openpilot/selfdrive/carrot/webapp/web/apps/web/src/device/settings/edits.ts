import { createSignal } from 'solid-js';
import type { EditSource, SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { copy } from './labels';
import { validValue, type Value } from './ValueField';

/** `replaced`: a newer value of the same setting took over, and that one is reported. */
type Result = 'saved' | 'replaced' | 'conflict' | 'failed' | 'unknown' | 'historyFailed';
export type SaveSetting = (name: string, value: Value, version: string, source?: EditSource) => Promise<Result>;
export type SaveUnit = (name: string, index: number, expected: number) => Promise<boolean>;

export function editableSetting(snapshot: SettingsSnapshot, name?: string) {
  if (!name) return;
  const version = snapshot.versions?.[name];
  const current = snapshot.values[name];
  if (!version || !validValue(snapshot.items[name], name, current)) return;
  return { name, version };
}

type Problem = Exclude<Result, 'saved' | 'replaced'> | 'unitFailed' | 'invalidValue';
type Change = { name: string; value: Value; source?: EditSource; done?: () => void };

/** Every control saves its value at once. A problem stays beside the setting until it is changed again. */
export function createEdits(props: { snapshot: SettingsSnapshot; locale: Locale; save: SaveSetting; saveUnit: SaveUnit }) {
  const [problems, setProblems] = createSignal<Record<string, Problem | undefined>>({});
  const [confirming, setConfirming] = createSignal<Change>();
  const report = (name: string, problem?: Problem) => setProblems(previous => ({ ...previous, [name]: problem }));

  async function commit({ name, value, source, done }: Change) {
    const editor = editableSetting(props.snapshot, name);
    if (!editor || props.snapshot.values[name] === value) return;
    if (!validValue(props.snapshot.items[name], name, value)) return report(name, 'invalidValue');
    report(name);
    const result = await props.save(name, value, editor.version, source);
    if (result === 'replaced') return;
    if (result !== 'saved') report(name, result);
    if (result === 'saved' || result === 'historyFailed') done?.();
  }

  return {
    problem(name: string) {
      const problem = problems()[name];
      return problem && copy[props.locale][problem];
    },
    clear: () => setProblems({}),
    editable: (name: string) => !!editableSetting(props.snapshot, name),
    change(change: Change) {
      // Research mode limits what the driver monitor does. Ask before turning it on.
      if (change.name === 'DriverMonitoringMode' && change.value === 1 && props.snapshot.values[change.name] !== 1) {
        setConfirming(change);
      } else void commit(change);
    },
    async multiply(name: string, index: number) {
      const indices = props.snapshot.unit_indices;
      if (!indices) return;
      report(name);
      if (!await props.saveUnit(name, index, indices[name] ?? 0)) report(name, 'unitFailed');
    },
    confirming,
    cancel: () => setConfirming(undefined),
    confirm() {
      const change = confirming();
      setConfirming(undefined);
      if (change) void commit(change);
    },
  };
}
export type Edits = ReturnType<typeof createEdits>;
