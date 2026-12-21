import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, IconChevronDown, IconButton, IconInfo, IconStar, IconStarFilled } from '@carrot/ui';
import { auditHref } from '../navigation';
import { LinkList } from '../LinkList';
import type { Locale } from '@/shared/lib/shell-copy';
import { DetailHeader } from '@/shared/ui/detail-header';
import { AuditDialog } from './AuditDialog';
import { copy } from './labels';
import { editableNumber, NumberEditor, type SaveSetting } from './NumberEditor';
import { ProfilesDialog } from './ProfilesDialog';
import type { ProfileTools } from './profiles';
import { settingsPage } from './queries';
import type { SettingsTools } from './tools';

export function SettingsView(props: {
  snapshot: SettingsSnapshot; href: string; locale: Locale; save: SaveSetting;
  profiles: ProfileTools; tools: SettingsTools; navigate: (href: string) => void; closeAudit: () => void;
}) {
  const page = createMemo(() => settingsPage(props.snapshot, props.href, props.locale));
  const editor = createMemo(() => editableNumber(props.snapshot, props.locale, page().detail?.name));
  const t = () => copy[props.locale];
  const [favoriteRequested, setFavoriteRequested] = createSignal(false);
  createEffect(() => props.href, () => { setFavoriteRequested(false); props.profiles.close(); });
  const favorite = () => props.snapshot.favorites?.includes(page().detail?.name ?? '') ?? false;
  const toggle = () => {
    const name = page().detail?.name;
    if (!name || props.tools.busy()) return;
    setFavoriteRequested(true);
    void props.tools.setFavorite(name, !favorite());
  };
  return (
    <>
      <Show when={page().back} fallback={
        <header class="cw-page-head">
          <div class="cw-page-head__main">
            <h1 class="cw-page-head__title">{page().title}</h1>
            <Show when={!props.snapshot.versions}><span class="cw-page-head__meta">{t().readOnly}</span></Show>
            <Show when={props.tools.enabled()}>
              <IconButton size="sm" label={t().audit} aria-haspopup="dialog" onClick={() => props.navigate(auditHref)}>
                <IconInfo />
              </IconButton>
            </Show>
          </div>
          <Show when={props.profiles.enabled()}>
            <Button class="cw-page-head__control" variant="secondary" size="sm" aria-haspopup="dialog"
              aria-expanded={props.profiles.opened()} onClick={() => props.profiles.show()}>
              {t().profile} <IconChevronDown class="cw-icon--sm" />
            </Button>
          </Show>
        </header>
      }>{back =>
        <DetailHeader title={page().title} back={back().href} backLabel={back().title}>
          <Show when={!props.snapshot.versions || (page().detail && !editor())}>
            <span class="cw-supporting-text detail-header__meta">{t().readOnly}</span>
          </Show>
          <Show when={page().detail && props.snapshot.favorites && props.snapshot.can_customize}>
            <IconButton label={favorite() ? t().removeFavorite : t().addFavorite} pressed={favorite()}
              disabled={props.tools.busy()} onClick={toggle}>
              <Show when={favorite()} fallback={<IconStar />}><IconStarFilled /></Show>
            </IconButton>
          </Show>
        </DetailHeader>
      }</Show>
      <Show when={page().detail}>{detail =>
        <>
          <Show when={favoriteRequested() && props.tools.error()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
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
        <p class="app-sheet-empty">{page().empty ?? t().empty}</p>
      </Show>
      <Show when={props.profiles.opened()}>
        <ProfilesDialog tools={props.profiles} locale={props.locale} snapshot={props.snapshot} onClose={props.profiles.close} />
      </Show>
      <Show when={props.tools.enabled() && props.href === auditHref}>
        <AuditDialog snapshot={props.snapshot} locale={props.locale} tools={props.tools} onClose={props.closeAudit} />
      </Show>
    </>
  );
}
