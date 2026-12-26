import { For, Show } from 'solid-js';
import type { labels } from './labels';
import { mountAxes, type MountAxis } from './model';
import type { MountState } from './sensor';
import { WayIcon } from './WayIcon';

/** Where the device points now, as the device's own screen shows it. */
export function MountReadings(props: { state: MountState; t: (typeof labels)['ko'] }) {
  const check = (axis: MountAxis) => props.state.checks[mountAxes.indexOf(axis)];
  const words = (axis: MountAxis) => {
    const { angle, points, amount, level, way } = check(axis);
    if (angle === null) return props.t.unknown;
    const now = props.t.now(points && props.t[points], angle.toFixed(1));
    return now + ', ' + (level === 'bad' ? props.t.turn(props.t[way], amount.toFixed(1)) : level === 'good' ? props.t.fits : props.t.unknown);
  };
  return (
    <dl class="mount-readings" aria-label={props.t.readings}>
      <For each={mountAxes}>{axis => (
        <div data-axis={axis} data-level={check(axis).level}>
          <dt class="cw-supporting-text">{props.t[axis]}</dt>
          <dd>
            <span class="mount-readings__value" aria-hidden="true">{check(axis).angle === null ? '–' : check(axis).angle?.toFixed(1) + '°'}</span>
            <Show when={check(axis).points}>{way => <WayIcon way={way()} />}</Show>
            <span class="cw-visually-hidden">{words(axis)}</span>
          </dd>
        </div>
      )}</For>
    </dl>
  );
}
