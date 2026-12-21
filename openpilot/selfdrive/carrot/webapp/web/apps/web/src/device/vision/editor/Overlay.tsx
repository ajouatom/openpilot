import { For } from 'solid-js';
import type { VisionPoint } from '@carrot/protocol';
import { type Draft, pixel, type Side, sides } from './draft';

export function Overlay(props: { draft: Draft; disabled: boolean }) {
  const { config, index, side } = props.draft;
  let drag: { id: number; start: VisionPoint; moved: boolean } | undefined;

  function position(event: PointerEvent, rect: DOMRect) {
    return pixel(config(), (event.clientX - rect.left) * config().width / rect.width,
      (event.clientY - rect.top) * config().height / rect.height);
  }

  function start(event: PointerEvent & { currentTarget: SVGSVGElement }) {
    if (props.disabled || drag || event.button !== 0 || !event.isPrimary) return;
    const rect = event.currentTarget.getBoundingClientRect();
    const point = position(event, rect);
    // Resolve overlapping touch targets in screen pixels, preferring the active side on ties.
    let nearest = 22;
    let hit: { side: Side; index: number } | undefined;
    for (const key of [side(), side() === 'poly_left' ? 'poly_right' : 'poly_left'] as const) {
      for (const [i, [x, y]] of config()[key].entries()) {
        const distance = Math.hypot((x - point[0]) * rect.width / config().width, (y - point[1]) * rect.height / config().height);
        if (distance >= nearest) continue;
        nearest = distance;
        hit = { side: key, index: i };
      }
    }
    if (!hit) return props.draft.add(point);
    props.draft.select(hit.side, hit.index);
    event.currentTarget.setPointerCapture(event.pointerId);
    drag = { id: event.pointerId, start: point, moved: false };
  }

  function move(event: PointerEvent & { currentTarget: SVGSVGElement }) {
    if (props.disabled || !drag || drag.id !== event.pointerId) return;
    const next = position(event, event.currentTarget.getBoundingClientRect());
    const point = props.draft.selected();
    if (!point) return;
    const target = pixel(config(), point[0] + next[0] - drag.start[0], point[1] + next[1] - drag.start[1]);
    drag.start = next;
    if (target[0] === point[0] && target[1] === point[1]) return;
    props.draft.move(target, !drag.moved);
    drag.moved = true;
  }

  // Inference scales each axis independently when the saved coordinate space differs from the JPEG.
  return (
    <svg aria-hidden="true" class="vision-editor__scene" preserveAspectRatio="none"
      viewBox={`0 0 ${config().width} ${config().height}`} onPointerDown={start} onPointerMove={move}
      onLostPointerCapture={() => { drag = undefined; }}>
      <For each={sides}>{key => {
        const points = () => config()[key].map(point => point.join(',')).join(' ');
        return (
          <g data-active={side() === key ? 'true' : undefined}>
            <polygon points={points()} fill="none" stroke="var(--cw-fg-inverse)" stroke-width="5" vector-effect="non-scaling-stroke" />
            <polygon points={points()} fill="currentColor" fill-opacity=".2" stroke="currentColor"
              stroke-width="2" vector-effect="non-scaling-stroke" />
            <For each={config()[key]}>{([x, y], i) => {
              const selected = () => side() === key && index() === i();
              const w = () => config().width * (selected() ? .034 : .019);
              const h = () => config().height * (selected() ? .054 : .03);
              return (
                <rect x={x - w() / 2} y={y - h() / 2} width={w()} height={h()}
                  fill={selected() ? 'var(--cw-accent-bg-default)' : 'var(--cw-fg-default)'}
                  stroke="var(--cw-fg-inverse)" stroke-width="2" vector-effect="non-scaling-stroke" />
              );
            }}</For>
          </g>
        );
      }}</For>
    </svg>
  );
}
