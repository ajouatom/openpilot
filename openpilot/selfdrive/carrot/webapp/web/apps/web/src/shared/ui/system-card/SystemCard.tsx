import { createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import './system-card.css';

export function SystemCard(props: { title: string; setup?: boolean; children: JSX.Element }) {
  const id = createUniqueId();
  return (
    <section class={props.setup ? 'system-card system-card--setup' : 'system-card'} aria-labelledby={id}>
      <h2 id={id} class="cw-section-title system-card__title">{props.title}</h2>
      <ul class="system-card__list" aria-label={props.title}>{props.children}</ul>
    </section>
  );
}
