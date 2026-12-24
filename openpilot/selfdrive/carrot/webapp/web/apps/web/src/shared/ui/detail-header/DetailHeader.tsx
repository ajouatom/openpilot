import { Show, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconChevronLeft } from '@carrot/ui';
import './detail-header.css';

interface BackProps {
  title: string;
  backLabel: string;
  back: string | (() => void);
  backClass?: string;
}

export function DetailBack(props: BackProps) {
  const content = () => <>
    <IconChevronLeft class="detail-back__icon" aria-hidden="true" />
    <span class="cw-section-title detail-back__title">{props.title}</span>
  </>;
  const name = () => props.title + ' · ' + props.backLabel;
  const classes = () => 'cw-page-back ' + (props.backClass ?? '');
  const href = () => typeof props.back === 'string' ? props.back : undefined;
  return (
    <Show when={href()} fallback={
      <button type="button" class={classes()} aria-label={name()} title={props.title}
        onClick={() => { if (typeof props.back === 'function') props.back(); }}>
        {content()}
      </button>
    }>
      <a class={classes()} data-route-back="" href={href()} aria-label={name()} title={props.backLabel}>{content()}</a>
    </Show>
  );
}

export function DetailHeader(props: BackProps & { class?: string; children?: JSX.Element }) {
  const [scrolled, setScrolled] = createSignal(false);
  onSettled(() => {
    const sync = () => setScrolled(window.scrollY > 0);
    sync();
    window.addEventListener('scroll', sync, { passive: true });
    return () => window.removeEventListener('scroll', sync);
  });

  return (
    <header class={'detail-header ' + (props.class ?? '')} data-scrolled={scrolled() || undefined}>
      <h1 class="cw-section-title detail-heading" aria-label={props.title}>
        <DetailBack {...props} />
      </h1>
      {props.children}
    </header>
  );
}
