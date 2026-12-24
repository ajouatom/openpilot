import { For, Show, createSignal, createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { ActionMenu, type ActionMenuItem, Button, Dialog, IconDisplay, IconDownload, IconPlay } from '@carrot/ui';

type Download = { url: string; label: string; title: string };

export function ScreenDownload(props: { file: Download; name: string; compact?: boolean }) {
  return (
    <a class={props.compact ? 'cw-icon-btn log-player__save' : 'cw-btn cw-btn--secondary cw-btn--sm logs-screen-card__download'}
      href={props.file.url} download={props.name} title={props.file.title} aria-label={props.file.label}
      onClick={event => { if (event.detail > 1) event.preventDefault(); }}>
      <IconDownload class={props.compact ? 'cw-icon' : 'cw-icon cw-icon--sm'} />
      <Show when={!props.compact}><span>{props.file.title}</span></Show>
    </a>
  );
}

/** The play button stretches over the card. File actions are independent siblings. */
export function ScreenCard(props: {
  id: string; name: string; time?: string; description: string; duration?: string; thumbnail?: string;
  activeLabel?: string; play?: { label: string; open: () => void }; download?: Download;
  menuLabel: string; menuTitle: string; items: readonly ActionMenuItem[];
  cardRef?: (node: HTMLElement) => void;
}) {
  const titleId = createUniqueId();
  const [failed, setFailed] = createSignal<string>();
  const image = () => (
    <span class="logs-screen-card__image" aria-hidden="true">
      <Show when={props.thumbnail && props.thumbnail !== failed()} fallback={<IconDisplay class="cw-icon cw-icon--sm" />}>
        <img class="logs-frame" src={props.thumbnail} alt="" loading="lazy" decoding="async"
          onError={event => setFailed(event.currentTarget.getAttribute('src') ?? undefined)} />
      </Show>
      <Show when={props.play}><span class="logs-screen-card__play"><IconPlay class="cw-icon" /></span></Show>
      <Show when={props.duration}><span class="logs-screen-card__duration">{props.duration}</span></Show>
    </span>
  );
  return (
    <article ref={node => props.cardRef?.(node)} aria-labelledby={titleId} class="logs-card logs-card--screen"
      data-record={props.id} data-active={String(Boolean(props.activeLabel))}>
      <div class="logs-screen-card__row">
        <Show when={props.play} fallback={<span class="logs-screen-card__thumb">{image()}</span>}>
          {play => (
            <button type="button" class="logs-screen-card__thumb" aria-haspopup="dialog"
              aria-label={[play().label, props.duration].filter(Boolean).join(' · ')}
              onClick={() => play().open()}>
              {image()}
            </button>
          )}
        </Show>
        <div class="logs-card__meta">
          <h2 id={titleId} class="cw-section-title logs-card__time">{props.time || props.name}</h2>
          <p class="cw-supporting-text logs-card__details">
            <Show when={props.activeLabel}><strong>{props.activeLabel}</strong></Show>
            <Show when={props.time}><span class="logs-card__title">{props.name}</span></Show>
            <span>{props.description}</span>
          </p>
        </div>
        <div class="logs-card__actions logs-screen-card__actions">
          <Show when={props.download}>{file => <ScreenDownload file={file()} name={props.name} />}</Show>
          <Show when={props.items.length}>
            <ActionMenu class="logs-screen-card__menu" label={props.menuLabel} menuLabel={props.menuTitle} items={props.items} />
          </Show>
        </div>
      </div>
    </article>
  );
}

export function FileInfoDialog(props: {
  title: string; closeLabel: string; name: string; onClose: () => void;
  rows: readonly (readonly string[])[]; children?: JSX.Element;
}) {
  return (
    <Dialog open title={props.title} closeLabel={props.closeLabel} onClose={props.onClose}
      class="logs-file-dialog" focusableBody
      footer={<Button variant="secondary" onClick={props.onClose}>{props.closeLabel}</Button>}>
      <div class="logs-file-dialog__body">
        <p class="logs-file-dialog__name">{props.name}</p>
        {props.children}
        <dl class="logs-kv">
          <For each={props.rows}>
            {([label, value]) => <div class="logs-kv__row"><dt>{label}</dt><dd>{value}</dd></div>}
          </For>
        </dl>
      </div>
    </Dialog>
  );
}
