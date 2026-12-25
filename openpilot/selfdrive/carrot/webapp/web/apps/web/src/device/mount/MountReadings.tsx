import { For, Show } from 'solid-js';
import type { labels } from './labels';
import { mountAxes, type MountAxis } from './model';
import type { MountState } from './sensor';
import { WayIcon } from './WayIcon';

/** The degrees that are left and the way to turn. */
export function MountReadings(props: { state: MountState; t: (typeof labels)['ko'] }) {
  const check = (axis: MountAxis) => props.state.checks[mountAxes.indexOf(axis)];
  const words = (axis: MountAxis) => {
    const { amount, close, level, way } = check(axis);
    if (amount === null || level === 'unknown') return props.t.unknown;
    return close ? props.t.done : props.t.more(props.t[way], amount.toFixed(1));
  };
  return (
    <dl class="mount-readings" aria-label={props.t.readings}>
      <For each={mountAxes}>{axis => (
        <div data-axis={axis} data-level={check(axis).level}>
          <dt class="cw-supporting-text">{props.t[axis]}</dt>
          <dd>
            <span class="mount-readings__value" aria-hidden="true">{check(axis).amount === null ? '–' : check(axis).amount?.toFixed(1) + '°'}</span>
            <Show when={check(axis).level !== 'unknown'}><WayIcon check={check(axis)} /></Show>
            <span class="cw-visually-hidden">{words(axis)}</span>
          </dd>
        </div>
      )}</For>
    </dl>
  );
}
