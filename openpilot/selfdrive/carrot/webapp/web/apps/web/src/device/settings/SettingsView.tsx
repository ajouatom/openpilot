import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import type { Capabilities, SettingsSnapshot } from '@carrot/protocol';
import { Button, IconChevronDown, IconButton, IconInfo, IconStar, IconStarFilled } from '@carrot/ui';
import { auditHref } from '../navigation';
import { LinkList } from '../LinkList';
import type { Locale } from '@/shared/lib/shell-copy';
import { SettingFacts } from '@/shared/ui/setting-detail';
import { DetailHeader } from '@/shared/ui/detail-header';
import { AuditDialog } from './AuditDialog';
import { copy } from './labels';
import { editableNumber, NumberEditor, type SaveSetting } from './NumberEditor';
import { SettingContext } from './SettingContext';
import { ProfilesDialog } from './ProfilesDialog';
import type { ProfileTools } from './profiles';
import { settingsPage, visibleSettingsCount } from './queries';
import { createCompactLayout, SettingsLayout } from './SettingsLayout';
import type { SettingsTools } from './tools';

export function SettingsView(props: {
  snapshot: SettingsSnapshot; href: string; locale: Locale; save: SaveSetting;
  features?: Capabilities; profiles: ProfileTools; tools: SettingsTools; navigate: (href: string) => void; closeAudit: () => void;
}) {
  const compact = createCompactLayout();
  // An audit opened from the sidebar overlays the current group and its draft.
  const href = createMemo<string>(previous => props.href === auditHref ? previous ?? '/settings' : props.href);
  const route = createMemo(() => settingsPage(props.snapshot, href(), props.locale, !compact()));
  // Keep the departing group visible during a mobile slide back to the index.
  const page = createMemo<ReturnType<typeof settingsPage>>(previous =>
    compact() && !route().back && previous?.group && !previous.detail ? previous : route());
  const count = createMemo(() => visibleSettingsCount(props.snapshot));
  const editor = createMemo(() => editableNumber(props.snapshot, props.locale, page().detail?.name));
  const [suggestion, setSuggestion] = createSignal<{ version: string; value: number }>();
  const t = () => copy[props.locale];
  const [favoriteRequested, setFavoriteRequested] = createSignal(false);
  createEffect(href, () => { setFavoriteRequested(false); setSuggestion(undefined); props.profiles.close(); });
  const favorite = () => props.snapshot.favorites?.includes(page().detail?.name ?? '') ?? false;
  const toggle = () => {
    const name = page().detail?.name;
    if (!name || props.tools.busy()) return;
    setFavoriteRequested(true);
    void props.tools.setFavorite(name, !favorite());
  };
  return (
    <>
      <SettingsLayout snapshot={props.snapshot} locale={props.locale} href={href()} compact={compact()}
        group={route().group} title={page().title} open={!!route().back} header={
          <header class="cw-page-head">
            <div class="device-settings__title">
              <div class="cw-page-head__main">
                <h1 class="cw-page-head__title">{t().settings}</h1>
                <span class="cw-page-head__meta">{t().settingCount.replace('{count}', String(count()))}</span>
                <Show when={!props.snapshot.versions && !page().detail}><span class="cw-page-head__meta">{t().readOnly}</span></Show>
              </div>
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
        }>
        <Show when={(compact() || page().detail) && page().back} fallback={
          <Show when={page().group}>
            <div class="cw-page-head__main">
              <h2 class="cw-section-title">{page().title}</h2>
              <span class="cw-supporting-text">{t().settingCount.replace('{count}', String(page().count))}</span>
            </div>
          </Show>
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
            <SettingFacts currentLabel={t().current} defaultLabel={t().default} rangeLabel={t().range}
              current={detail().current} defaultValue={detail().default} range={detail().range} />
            <Show when={editor()}>{field =>
              <NumberEditor field={field()} suggestion={suggestion()} locale={props.locale} save={props.save} />
            }</Show>
            <SettingContext snapshot={props.snapshot} name={detail().name} description={detail().description}
              locale={props.locale} features={props.features} tools={props.tools}
              select={editor() && !props.tools.busy() ? value => setSuggestion({ version: editor()!.version, value }) : undefined} />
          </>
        }</Show>
        <For each={page().back ? page().sections : []}>{section =>
          <section class="app-prefs-group">
            <Show when={section.title}>
              <Show when={compact() || page().detail} fallback={<h3 class="cw-section-label">{section.title}</h3>}>
                <h2 class="cw-section-label">{section.title}</h2>
              </Show>
            </Show>
            <LinkList entries={section.rows} compact />
          </section>
        }</For>
        <Show when={page().back && !page().detail && !page().sections.length}>
          <p class="app-sheet-empty">{page().empty ?? t().empty}</p>
        </Show>
      </SettingsLayout>
      <Show when={props.profiles.opened()}>
        <ProfilesDialog tools={props.profiles} locale={props.locale} snapshot={props.snapshot} onClose={props.profiles.close} />
      </Show>
      <Show when={props.tools.enabled() && props.href === auditHref}>
        <AuditDialog snapshot={props.snapshot} locale={props.locale} tools={props.tools} onClose={props.closeAudit} />
      </Show>
    </>
  );
}
