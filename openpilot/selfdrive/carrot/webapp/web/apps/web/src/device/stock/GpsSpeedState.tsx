import { createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { readLegacy } from '../legacy';
import { describeGpsSpeed, type GpsSpeed } from './gps-speed';

/** The learned GPS speed correction, under the camera calibration. */
export function GpsSpeedState(props: { locale: Locale }) {
  const [data, setData] = createSignal<GpsSpeed>();
  const request = new AbortController();
  onCleanup(() => request.abort());
  onSettled(() => {
    // Without an answer the window still shows the camera calibration.
    void readLegacy<{ gps_speed?: GpsSpeed }>('/api/calibration_status', request.signal)
      .then(status => { if (!request.signal.aborted) setData(status.gps_speed); }, () => {});
  });
  const text = () => {
    const state = data();
    return state && describeGpsSpeed(state, props.locale);
  };
  return (
    <Show when={text()}>{state =>
      <section class="stock-document" data-gps-speed>
        <h3>{state().title}</h3>
        <For each={state().lines}>{line => <p>{line}</p>}</For>
        <h4>{state().guide}</h4>
        <ul><For each={state().rules}>{rule => <li>{rule}</li>}</For></ul>
      </section>
    }</Show>
  );
}
