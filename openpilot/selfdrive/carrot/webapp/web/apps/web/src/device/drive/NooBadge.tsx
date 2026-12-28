import { Show, createSignal, onCleanup, onSettled } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { readLegacy } from '../legacy';

const labels = {
  ko: { active: 'NOO 작동 중', waiting: 'NOO 대기, 경로 없음', no_map: 'NOO 경로 지도 없음' },
  en: { active: 'NOO active', waiting: 'NOO waiting, no route', no_map: 'NOO has no route map' },
  'zh-Hans': { active: 'NOO 运行中', waiting: 'NOO 待机，无路线', no_map: 'NOO 没有路线地图' },
};
type State = keyof typeof labels.ko;

const periodMs = 1000;
// One or two answers lost over Wi-Fi do not hide the badge.
const staleMs = 3500;

/** Whether navigation on openpilot is active, waiting or without a map. The device decides, as for its own screen. */
export function NooBadge(props: { locale: Locale; guided: () => boolean }) {
  const [state, setState] = createSignal<State>();
  const visit = new AbortController();
  let timer: number | undefined;
  let received = 0;

  async function poll() {
    if (!document.hidden) {
      const request = new AbortController();
      const late = window.setTimeout(() => request.abort(), staleMs);
      try {
        const answer = await readLegacy<{ state: string | null }>('/api/navigation/noo?guided=' + Number(props.guided()), request.signal);
        received = performance.now();
        setState(answer.state && Object.hasOwn(labels.ko, answer.state) ? answer.state as State : undefined);
      } catch {
        if (performance.now() - received > staleMs) setState(undefined);
      } finally {
        clearTimeout(late);
      }
    }
    if (!visit.signal.aborted) timer = window.setTimeout(poll, periodMs);
  }
  onSettled(() => { void poll(); });
  onCleanup(() => { visit.abort(); clearTimeout(timer); });

  return (
    <Show when={state()}>{shown =>
      <div class="drive-noo" role="status" data-state={shown()} aria-label={labels[props.locale][shown()]}>NOO</div>
    }</Show>
  );
}
