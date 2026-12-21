import { createSignal } from 'solid-js';
import type { VisionConfig, VisionPoint } from '@carrot/protocol';

export const sides = ['poly_left', 'poly_right'] as const;
export type Side = typeof sides[number];
export const limit = 64;

export function validation(config: VisionConfig) {
  if (!config.poly_left.length && !config.poly_right.length) return 'empty';
  if (sides.some(side => config[side].length > 0 && config[side].length < 3)) return 'minimum';
}

function same(a: VisionPoint[], b: VisionPoint[]) {
  return a === b || a.length === b.length && a.every(([x, y], i) => x === b[i][0] && y === b[i][1]);
}

export function matches(a: VisionConfig, b: VisionConfig) {
  return a.width === b.width && a.height === b.height && sides.every(key => same(a[key], b[key]));
}

export function pixel(config: VisionConfig, x: number, y: number): VisionPoint {
  return [Math.min(config.width - 1, Math.max(0, Math.round(x))), Math.min(config.height - 1, Math.max(0, Math.round(y)))];
}

type Edit = { config: VisionConfig; side: Side; index: number };

export function createDraft(onEdit: () => void) {
  const initial: VisionConfig = { width: 0, height: 0, poly_left: [], poly_right: [] };
  const [saved, setSaved] = createSignal(initial);
  const [draft, setDraft] = createSignal<Edit>({ config: initial, side: 'poly_left', index: 0 });
  const [history, setHistory] = createSignal<Edit[]>([]);
  const config = () => draft().config;
  const side = () => draft().side;
  const index = () => draft().index;
  const points = () => config()[side()];
  const selected = () => points()[index()];

  function reset(value: VisionConfig, keepSelection = false) {
    setSaved(value);
    if (keepSelection) setDraft(old => ({ ...old, config: value }));
    else setDraft({ config: value, side: value.poly_right.length && !value.poly_left.length ? 'poly_right' : 'poly_left', index: 0 });
    setHistory([]);
  }

  function change(list: VisionPoint[], next: number, record = true) {
    if (same(points(), list)) return;
    const before = draft();
    if (record) setHistory(entries => [...entries.slice(-39), before]);
    setDraft({ config: { ...config(), [side()]: list }, index: next, side: side() });
    onEdit();
  }

  function add(point?: VisionPoint) {
    if (points().length >= limit) return;
    if (!point) {
      // Keep keyboard additions visible even if the previous point hasn't moved yet.
      const { width, height } = config();
      const i = points().length;
      const column = i % 8;
      const row = Math.floor(i / 8);
      const x = (side() === 'poly_left' ? .25 : .75) + (column - 3) * .05;
      const y = .8 - row * .08 - (column % 2) * .04;
      point = pixel(config(), width * x, height * y);
    }
    change([...points(), point], points().length);
  }

  function move(point: VisionPoint, record = true) {
    change(points().map((p, i) => i === index() ? point : p), index(), record);
  }

  function undo() {
    const previous = history().at(-1);
    if (!previous) return;
    setDraft(previous);
    setHistory(entries => entries.slice(0, -1));
    onEdit();
  }

  return {
    config, side, index, points, selected, reset, add, move, undo,
    select: (side: Side, index: number) => setDraft(old => ({ ...old, side, index })),
    remove: () => change(points().filter((_, i) => i !== index()), Math.max(0, index() - 1)),
    canUndo: () => history().length > 0,
    dirty: () => !matches(config(), saved()),
  };
}

export type Draft = ReturnType<typeof createDraft>;
