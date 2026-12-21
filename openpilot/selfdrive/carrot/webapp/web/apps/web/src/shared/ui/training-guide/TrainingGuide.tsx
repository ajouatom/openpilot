import { createSignal, Show } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import './guide.css';

interface GuideProps {
  pages: number;
  src: (page: number) => string;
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
}

export function TrainingGuide(props: GuideProps) {
  const [page, turn] = createSignal(1);
  const [failed, fail] = createSignal(false);
  const last = () => page() >= props.pages;
  const move = (next: number) => {
    fail(false);
    turn(next);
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
          <img class="device-guide" src={props.src(index)} alt={props.t.dvImage.replace('{page}', String(index))}
            onError={() => { if (index === page()) fail(true); }} />
        }</Show>
      </Show>
    </Dialog>
  );
}
