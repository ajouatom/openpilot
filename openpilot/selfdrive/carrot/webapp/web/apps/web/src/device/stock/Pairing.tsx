import { createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { apiJson } from '@carrot/protocol';
import { Dialog, Spinner } from '@carrot/ui';
import { renderQrBlob } from '@/shared/lib/backup-image';
import type { Labels } from './labels';

type State = 'pairLoading' | 'pairDisabled' | 'pairPaired' | 'pairUnregistered' | 'pairError';
const states = { disabled: 'pairDisabled', paired: 'pairPaired', unregistered: 'pairUnregistered' } as const;

/** The link and QR code of the device's own pairing screen. */
export function Pairing(props: { t: Labels; close: () => void }) {
  const [state, setState] = createSignal<State>('pairLoading');
  const [code, setCode] = createSignal<{ link: string; image: string }>();
  const controller = new AbortController();
  onSettled(() => { void load(); });
  onCleanup(() => {
    controller.abort();
    const shown = code();
    if (shown) URL.revokeObjectURL(shown.image);
  });

  async function load() {
    const { signal } = controller;
    try {
      const answer = await apiJson('post', '/api/v1/system/pairing', { signal });
      if (signal.aborted) return;
      if (answer?.state !== 'ready') return setState(states[answer?.state] ?? 'pairError');
      // The device owns the address. Only a web page may open from here.
      if (new URL(answer.url).protocol !== 'https:') return setState('pairError');
      const image = await renderQrBlob(answer.url, 'Byte');
      if (!signal.aborted) setCode({ link: answer.url, image: URL.createObjectURL(image) });
    } catch {
      if (!signal.aborted) setState('pairError');
    }
  }

  return (
    <Dialog open title={props.t.dvPair} closeLabel={props.t.close} onClose={props.close}>
      <div class="device-pairing" data-pairing={code() ? 'ready' : state()}>
        <Show when={code()} fallback={
          <p role={state() === 'pairError' ? 'alert' : 'status'}>
            <Show when={state() === 'pairLoading'}><Spinner size="sm" /> </Show>{props.t[state()]}
          </p>
        }>{shown => <>
          <p>{props.t.pairScan}</p>
          <img class="device-pairing__code" src={shown().image} alt={props.t.dvPair} />
          <a class="cw-btn cw-btn--primary cw-btn--sm" href={shown().link} target="_blank" rel="noopener noreferrer">{props.t.pairOpen}</a>
          <p class="cw-supporting-text">{props.t.pairNote}</p>
        </>}</Show>
      </div>
    </Dialog>
  );
}
