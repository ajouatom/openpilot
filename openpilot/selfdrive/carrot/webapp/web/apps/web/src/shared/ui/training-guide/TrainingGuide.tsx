import { createSignal, onCleanup, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import './guide.css';

type GuideProps = {
  pages: number;
  t: {
    dvGuide: string;
    dvPrevious: string;
    dvNext: string;
    dvImage: string;
    dvImageError: string;
    close: string;
    retry: string;
  };
  close: () => void;
} & (
  | { src: (page: number) => string }
  | { load: (page: number, signal: AbortSignal) => Promise<Blob>; loading: string }
);

function GuidePage(props: { guide: GuideProps; index: number; fail: () => void }) {
  const controller = new AbortController();
  let url: string | undefined;
  onCleanup(() => {
    controller.abort();
    if (url) URL.revokeObjectURL(url);
  });
  const fail = () => { if (!controller.signal.aborted) props.fail(); };
  const image = (src: string) => (
    <img class="device-guide" src={src} alt={props.guide.t.dvImage.replace('{page}', String(props.index))} onError={fail} />
  );
  const guide = props.guide;
  if ('src' in guide) return image(guide.src(props.index));

  const [source, setSource] = createSignal<string>();
  void guide.load(props.index, controller.signal).then(blob => {
    if (controller.signal.aborted) return;
    url = URL.createObjectURL(blob);
    setSource(url);
  }).catch(fail);
  return (
    <Show keyed when={source()} fallback={
      <div class="device-guide device-guide--loading" role="status"><span><Spinner size="sm" /> {guide.loading}</span></div>
    }>{image}</Show>
  );
}

export function TrainingGuide(props: GuideProps) {
  const [page, turn] = createSignal(1);
  const [failed, fail] = createSignal(false);
  const last = () => page() >= props.pages;
  const move = (next: number) => {
    turn(next);
    fail(false);
  };
  return (
    <Dialog open wide focusableBody title={props.t.dvGuide} closeLabel={props.t.close} onClose={props.close}
      headerActions={<span class="cw-supporting-text" role="status">{page()} / {props.pages}</span>}
      footer={
        <>
          <Button variant="secondary" disabled={page() === 1} onClick={() => move(page() - 1)}>{props.t.dvPrevious}</Button>
          <Button variant="primary" onClick={() => last() ? props.close() : move(page() + 1)}>
            {last() ? props.t.close : props.t.dvNext}
          </Button>
        </>
      }>
      <Show when={!failed()} fallback={
        <div class="app-prefs-group__actions">
          <p role="alert">{props.t.dvImageError}</p>
          <Button variant="secondary" size="sm" onClick={() => fail(false)}>{props.t.retry}</Button>
        </div>
      }>
        <Show keyed when={page()}>{index =>
          <GuidePage guide={props} index={index} fail={() => fail(true)} />
        }</Show>
      </Show>
    </Dialog>
  );
}
