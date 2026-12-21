import { createMemo, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { LinkList } from '../LinkList';
import type { Locale } from '@/shared/lib/shell-copy';
import { DetailHeader } from '@/shared/ui/detail-header';
import { copy } from './labels';
import { editableNumber, NumberEditor, type SaveSetting } from './NumberEditor';
import { settingsPage } from './queries';

export function SettingsView(props: { snapshot: SettingsSnapshot; href: string; locale: Locale; save: SaveSetting }) {
  const page = createMemo(() => settingsPage(props.snapshot, props.href, props.locale));
  const editor = createMemo(() => editableNumber(props.snapshot, props.locale, page().detail?.name));
  const t = () => copy[props.locale];
  return (
    <>
      <Show when={page().back} fallback={
        <header class="cw-page-head">
          <h1 class="cw-page-head__title">{page().title}</h1>
          <Show when={!props.snapshot.versions}><span class="cw-page-head__meta">{t().readOnly}</span></Show>
        </header>
      }>{back =>
        <DetailHeader title={page().title} back={back().href} backLabel={back().title}>
          <Show when={!props.snapshot.versions || (page().detail && !editor())}>
            <span class="cw-supporting-text detail-header__meta">{t().readOnly}</span>
          </Show>
        </DetailHeader>
      }</Show>
      <Show when={page().detail}>{detail =>
        <>
          <dl class="app-sheet-list app-sheet-list--compact">
            <div class="app-sheet-pair">
              <dt class="cw-supporting-text">{t().current}</dt>
              <dd class="cw-section-title">{detail().current}</dd>
            </div>
            <div class="app-sheet-pair">
              <dt class="cw-supporting-text">{t().default}</dt>
              <dd class="cw-section-label">{detail().default}</dd>
            </div>
          </dl>
          <Show when={editor()}>{field =>
            <NumberEditor field={field()} locale={props.locale} save={props.save} />
          }</Show>
          <div class="app-prefs-group">
            <For each={detail().description.split('\n')}>{line =>
              <p>{line}</p>
            }</For>
            <p class="cw-supporting-text">{detail().name}</p>
          </div>
        </>
      }</Show>
      <For each={page().sections}>{section =>
        <section class="app-prefs-group">
          <Show when={section.title}><h2 class="cw-section-title">{section.title}</h2></Show>
          <LinkList entries={section.rows} compact />
        </section>
      }</For>
      <Show when={!page().detail && !page().sections.length}>
        <p class="app-sheet-empty">{t().empty}</p>
      </Show>
    </>
  );
}
