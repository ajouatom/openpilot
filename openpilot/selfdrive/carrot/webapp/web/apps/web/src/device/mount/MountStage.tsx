import { For, Show, createEffect, createSignal, onSettled } from 'solid-js';
import type { labels } from './labels';
import { mountAxes, type MountAxis } from './model';
import type { MountSource } from './source';
import { runMountStage } from './stage';
import { WayIcon } from './WayIcon';

export function MountStage(props: { source: MountSource; t: (typeof labels)['ko'] }) {
  let stage!: HTMLDivElement;
  let canvas!: HTMLCanvasElement;
  const tags = {} as Record<MountAxis, HTMLElement>;
  const [drawn, setDrawn] = createSignal<boolean>();
  const [pad, setPad] = createSignal<SVGSVGElement>();
  const check = (axis: MountAxis) => props.source.state().checks[mountAxes.indexOf(axis)];
  let running: ReturnType<typeof runMountStage> = null;
  createEffect(() => props.source.state(), () => { running?.wake(); });
  createEffect(() => [pad(), drawn()] as const, ([control]) => running?.control(control));
  onSettled(() => {
    running = runMountStage({ stage, canvas, tags, source: props.source });
    setDrawn(!!running);
    return () => { running?.stop(); running = null; };
  });
  return (
    <div class="mount-stage" ref={stage} data-ready={drawn() === undefined ? undefined : 'true'}>
      <canvas ref={canvas} class="mount-stage__view" role="img" tabindex="0" aria-label={props.t.stage} hidden={drawn() === false} />
      <Show when={drawn() === false}><p class="cw-supporting-text">{props.t.flat}</p></Show>
      <div aria-hidden="true">
        <For each={mountAxes}>{axis => (
          <span class="mount-tag" ref={el => { tags[axis] = el; }} hidden={!drawn() || check(axis).level !== 'bad'}>
            <WayIcon way={check(axis).way} />{check(axis).amount.toFixed(1)}°
          </span>
        )}</For>
      </div>
      <Show when={props.source.sample()}>
        <svg ref={setPad} class="mount-pad" viewBox="-50 -50 100 100" role="group" tabindex="0" aria-label={props.t.pad}>
          <circle class="mount-pad__hit" r="49" />
          <circle class="mount-pad__track" r="44" />
          <path class="mount-pad__zero" d="M0 -39V-35" />
          <circle class="mount-pad__knob" cy="-44" r="5" />
        </svg>
      </Show>
    </div>
  );
}
