import { createEffect, createMemo, createSignal, Show } from 'solid-js';
import type { Capabilities, SettingsSnapshot } from '@carrot/protocol';
import { Button, Dialog, IconChevronDown, IconButton, IconInfo, IconStar, IconStarFilled } from '@carrot/ui';
import { auditHref, profilesHref, type Restoration } from '../navigation';
import { SettingRows } from './SettingRows';
import type { Locale } from '@/shared/lib/shell-copy';
import { SettingFacts } from '@/shared/ui/setting-detail';
import { DetailHeader } from '@/shared/ui/detail-header';
import { AuditDialog } from './AuditDialog';
import { copy } from './labels';
import { editableSetting, SettingEditor, type SaveSetting, type SaveUnit } from './SettingEditor';
import { SettingContext } from './SettingContext';
import { ProfilesDialog } from './ProfilesDialog';
import type { ProfileTools } from './profiles';
import { settingsPage, visibleSettingsCount } from './queries';
import { createCompactLayout, SettingsLayout } from './SettingsLayout';
import type { SettingsTools } from './tools';

export function SettingsView(props: {
  snapshot: SettingsSnapshot; href: string; locale: Locale; save: SaveSetting; saveUnit: SaveUnit;
  catalog: (signal: AbortSignal) => Promise<SettingsSnapshot>;
  restore?: Restoration;
  origin?: { href: string; title: string };
  features?: Capabilities; profiles: ProfileTools; tools: SettingsTools; navigate: (href: string) => void; closePanel: () => void;
}) {
  const compact = createCompactLayout();
  // A panel opened from the sidebar overlays the current group and its draft.
  const profiles = () => props.href === profilesHref;
  const audit = () => props.href === auditHref;
  const href = createMemo<string>(previous => profiles() || audit() ? previous ?? '/settings' : props.href);
  const route = createMemo(() => settingsPage(props.snapshot, href(), props.locale, !compact()));
  // Keep the departing group visible during a mobile slide back to the index.
  const page = createMemo<ReturnType<typeof settingsPage>>(previous =>
    compact() && !route().back && previous?.group && !previous.detail ? previous : route());
  const count = createMemo(() => visibleSettingsCount(props.snapshot));
  const editor = createMemo(() => editableSetting(props.snapshot, page().detail?.name));
  const [suggestion, setSuggestion] = createSignal<{ name: string; version: string; value: number | string }>();
  const t = () => copy[props.locale];
  const [favoriteRequested, setFavoriteRequested] = createSignal(false);
  createEffect(href, () => { setFavoriteRequested(false); setSuggestion(undefined); });
  createEffect(() => editor()?.version, () => setSuggestion(undefined));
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
        group={route().group} restore={props.restore} title={page().title} open={!!route().back} header={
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
                aria-expanded={profiles()} onClick={() => props.navigate(profilesHref)}>
                {t().profile} <IconChevronDown class="cw-icon--sm" />
              </Button>
            </Show>
          </header>
        }>
        <Show when={(compact() || page().detail || page().unavailable) && page().back} fallback={
          <Show when={page().group}>
            <div class="cw-page-head__main">
              <h2 class="cw-section-title">{page().title}</h2>
              <span class="cw-supporting-text">{t().settingCount.replace('{count}', String(page().count))}</span>
            </div>
          </Show>
        }>{back =>
          <DetailHeader title={page().title} back={props.origin?.href ?? back().href} backLabel={props.origin?.title ?? back().title}>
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
            <Show keyed when={editor()?.name}>{name =>
              <SettingEditor name={name} title={page().title} description={detail().description}
                snapshot={props.snapshot} version={editor()!.version} suggestion={suggestion()}
                locale={props.locale} save={props.save} saveUnit={props.saveUnit} busy={props.tools.busy()} />
            }</Show>
            <SettingContext snapshot={props.snapshot} name={detail().name} description={detail().description}
              locale={props.locale} features={props.features} tools={props.tools}
              select={editor() && !props.tools.busy()
                ? value => setSuggestion({ name: detail().name, version: editor()!.version, value }) : undefined} />
          </>
        }</Show>
        <Show keyed when={page().back && (page().detail?.name ?? page().group ?? href())}>
          <SettingRows sections={page().sections} nested={!compact() && !page().detail}
            snapshot={props.snapshot} locale={props.locale} save={props.save} saveUnit={props.saveUnit} tools={props.tools} />
        </Show>
        <Show when={page().back && !page().detail && !page().sections.length}>
          <p class="app-sheet-empty">{page().empty ?? t().empty}</p>
        </Show>
      </SettingsLayout>
      <Show when={profiles() && props.profiles.enabled()}>
        <ProfilesDialog tools={props.profiles} locale={props.locale} snapshot={props.snapshot} onClose={props.closePanel} />
      </Show>
      <Show when={audit() && props.tools.enabled()}>
        <AuditDialog snapshot={props.snapshot} locale={props.locale} tools={props.tools} catalog={props.catalog} onClose={props.closePanel} />
      </Show>
      <Show when={(profiles() && !props.profiles.enabled()) || (audit() && !props.tools.enabled())}>
        <Dialog open backBehavior="route" title={profiles() ? t().profile : t().audit} closeLabel={t().close} onClose={props.closePanel}>
          <p role="status">{t().unavailable}</p>
        </Dialog>
      </Show>
    </>
  );
}
