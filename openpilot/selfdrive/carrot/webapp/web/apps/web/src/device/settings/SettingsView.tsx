import { createEffect, createMemo, createSignal, For, Show, untrack } from 'solid-js';
import type { Capabilities, ProfileInfo, SettingsSnapshot } from '@carrot/protocol';
import { Button, Dialog, IconChevronDown, IconButton, IconInfo, Skeleton, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { DetailHeader } from '@/shared/ui/detail-header';
import { LoadingRegion } from '@/shared/ui/loading';
import { auditHref, profilesHref, type Restoration } from '../navigation';
import { AuditDialog } from './AuditDialog';
import { createEdits, type SaveSetting, type SaveUnit } from './edits';
import { historyLabels } from './historyLabels';
import { copy } from './labels';
import { ProfileApply } from './ProfileApply';
import { ProfilesDialog } from './ProfilesDialog';
import { profileLabels, profileName } from './profileLabels';
import type { ProfileTools } from './profiles';
import { createProfileEdits, ProfileView } from './ProfileView';
import { catalogLinks, descriptionLines, itemTitle, listOf, profileHref, profileOf, settingOf, settingsPage, visibleSettingsCount } from './queries';
import { SettingDialog } from './SettingDialog';
import { SettingRows } from './SettingRows';
import { createCompactLayout, SettingsLayout } from './SettingsLayout';
import type { SettingsTools } from './tools';

const noticeKey = 'cw-history-notice-v1';
type Panel = 'profiles' | 'audit';

export function SettingsView(props: {
  snapshot: SettingsSnapshot; href: string; locale: Locale; save: SaveSetting; saveUnit: SaveUnit;
  catalog: (signal: AbortSignal) => Promise<SettingsSnapshot>; restore?: Restoration;
  /** A setting found by search, by its address. Show it in its list. */
  found?: string; onFound: () => void;
  features?: Capabilities; profiles: ProfileTools; tools: SettingsTools;
  navigate: (href: string, replace?: boolean) => void; closePanel: () => void;
}) {
  const t = () => copy[props.locale];
  const compact = createCompactLayout();
  const toast = createToast();
  const edits = createEdits(props);

  // Windows without an address of their own. A link to one opens it over the list.
  const [panel, setPanel] = createSignal<Panel>();
  const link = (href: string): Panel | undefined => href === profilesHref ? 'profiles' : href === auditHref ? 'audit' : undefined;
  let next: Panel | undefined;
  function back(open?: Panel) {
    next = open;
    props.navigate('/settings', true);
  }
  // Open once the address is the list, so Back only closes the window.
  createEffect(() => props.href, href => {
    const wanted = link(href);
    if (wanted) return back(wanted);
    if (next) setPanel(next);
    next = undefined;
  });

  const profileId = createMemo(() => profileOf(props.href));
  const item = createMemo(() => settingOf(props.href));
  const list = createMemo(() => link(props.href) ? '/settings' : listOf(props.href));
  createEffect(list, () => { edits.clear(); });
  const open = (name: string) => {
    const href = list();
    // A related setting takes over the window, so Back still returns to this list.
    props.navigate(href + (href.includes('?') ? '&' : '?') + 'item=' + name, !!item());
  };

  const [applying, setApplying] = createSignal<ProfileInfo>();
  const profile = createProfileEdits({
    get tools() { return props.profiles; }, get snapshot() { return props.snapshot; },
  }, profileId, () => !!applying());
  // Opening a setting inside a profile changes the address, not whether profiles are in use.
  const usesProfiles = createMemo(() => props.profiles.enabled() && (panel() === 'profiles' || !!profileId()));
  createEffect(usesProfiles, used => {
    if (!used) return;
    props.profiles.show();
    return props.profiles.close;
  });
  function applied(target: ProfileInfo, count: number) {
    const labels = profileLabels[props.locale];
    toast.show((count ? labels.applied.replace('{count}', String(count)) : labels.same)
      .replace('{name}', () => profileName(target, props.locale)));
  }
  async function apply(target: ProfileInfo) {
    if (!await props.profiles.preview(target.id)) return;
    const data = untrack(props.profiles.detail);
    if (!data) return;
    if (Object.keys(data.values).some(name => data.values[name] !== data.current[name])) setApplying(target);
    // Nothing would change. The profile only becomes the one in use.
    else if (await props.profiles.apply([])) applied(target, 0);
  }

  const listPage = createMemo(() => settingsPage(props.snapshot, list(), props.locale, !compact()));
  // An entry that is not offered here has no list row to open over.
  const target = createMemo(() => {
    const name = item();
    if (!name) return;
    const href = profileId() ? catalogLinks(props.snapshot).get(name) : props.href;
    return href ? settingsPage(props.snapshot, href, props.locale) : undefined;
  });
  const route = () => target()?.unavailable && !profileId() ? target()! : listPage();
  // Keep the departing group visible during a mobile slide back to the index.
  const page = createMemo<ReturnType<typeof settingsPage>>(previous =>
    compact() && !route().back && previous?.group ? previous : route());
  const found = createMemo(() => props.found && listOf(props.found) === props.href ? settingOf(props.found) : undefined);
  createEffect(() => {
    const name = found();
    if (!name) return;
    const listed = listPage().sections.some(section => section.rows.some(row =>
      row.name === name || row.children?.some(child => child.name === name)));
    return listed ? undefined : props.found;
  }, href => {
    // Some settings have no row anywhere. Their window is the only place to change them.
    if (!href) return;
    props.onFound();
    props.navigate(href, true);
  });
  const count = createMemo(() => visibleSettingsCount(props.snapshot));
  const counted = (n: number) => t().settingCount.replace('{count}', String(n));
  const profileLabel = () => {
    const current = props.snapshot.profile;
    return current ? [t().profile, profileName(current, props.locale),
      ...(current.matches ? [] : [profileLabels[props.locale].changed])].join(' · ') : t().profile;
  };
  const [seen, setSeen] = createSignal(readNotice());
  const notice = () => (props.snapshot.history_restarted ?? 0) > seen();
  return (
    <>
      <SettingsLayout snapshot={props.snapshot} locale={props.locale} href={list()} compact={compact()}
        group={profileId() ? undefined : listPage().group} restore={props.restore} opened={item() && !target()?.unavailable ? item() : undefined}
        found={found()} onFound={props.onFound}
        title={profileId() ? profile.name || t().profile : page().title} open={!!profileId() || !!route().back}
        select={href => props.navigate(href)} header={
          <>
            <header class="cw-page-head">
              <div class="device-settings__title">
                <div class="cw-page-head__main">
                  <h1 class="cw-page-head__title">{t().settings}</h1>
                  <span class="cw-page-head__meta">{counted(count())}</span>
                  <Show when={!props.snapshot.versions}><span class="cw-page-head__meta">{t().readOnly}</span></Show>
                </div>
                <Show when={props.tools.enabled()}>
                  <IconButton size="sm" label={t().audit} aria-haspopup="dialog" onClick={() => setPanel('audit')}>
                    <IconInfo />
                  </IconButton>
                </Show>
              </div>
              <Show when={props.profiles.enabled()}>
                <Button class="cw-page-head__control device-settings__profile" variant="secondary" size="sm" aria-haspopup="dialog"
                  aria-expanded={panel() === 'profiles'} aria-label={profileLabel()} title={profileLabel()} onClick={() => setPanel('profiles')}>
                  <span class="device-settings__profile-label">{profileLabel()}</span> <IconChevronDown class="cw-icon--sm" />
                </Button>
              </Show>
            </header>
            <Show when={notice()}>
              <div class="device-settings__notice" role="status">
                <p class="cw-supporting-text">{historyLabels[props.locale].notice}</p>
                <Button size="sm" variant="ghost" onClick={() => setSeen(writeNotice(props.snapshot.history_restarted!))}>{t().apply}</Button>
              </div>
            </Show>
          </>
        }>
        <Show when={profileId()} fallback={<>
          <Show when={(compact() || page().unavailable) && page().back} fallback={
            <Show when={page().group}>
              <div class="device-settings__heading">
                <h2 class="cw-section-title">{page().title}</h2>
                <span class="cw-supporting-text">{counted(page().count ?? 0)}</span>
              </div>
            </Show>
          }>
            <DetailHeader title={page().title} back={() => back()} backLabel={t().returnToList}>
              <Show when={page().count !== undefined}>
                <span class="cw-supporting-text detail-header__meta">{counted(page().count!)}</span>
              </Show>
            </DetailHeader>
          </Show>
          <Show keyed when={page().back && (page().group ?? list())}>
            <SettingRows sections={page().group ? page().sections : []} snapshot={props.snapshot} locale={props.locale}
              compact={compact()} edits={edits} tools={props.tools} open={open} />
          </Show>
          <Show when={page().back && !page().sections.length}>
            <p class="device-settings__empty" role="status">{page().empty ?? t().empty}</p>
          </Show>
        </>}>
          <Show when={props.profiles.enabled()} fallback={<p role="status">{t().unavailable}</p>}>
            <Show keyed when={profileId()}>
              <ProfileView profile={profile} tools={props.profiles} settings={props.tools} snapshot={props.snapshot}
                locale={props.locale} compact={compact()} open={open} apply={info => void apply(info)} back={() => back('profiles')} />
            </Show>
          </Show>
        </Show>
      </SettingsLayout>
      <AuditDialog open={panel() === 'audit' && props.tools.enabled()} snapshot={props.snapshot} locale={props.locale} tools={props.tools}
        catalog={props.catalog} onClose={() => setPanel(undefined)} onItem={name => {
          setPanel(undefined);
          const href = catalogLinks(props.snapshot).get(name);
          if (href) props.navigate(href);
        }} />
      <SettingDialog detail={target()?.detail} snapshot={props.snapshot} locale={props.locale} features={props.features}
        tools={props.tools} profile={profileId() ? profile : undefined} edits={edits} open={open}
        onSaved={toast.show} onClose={props.closePanel} />
      <ProfilesDialog open={panel() === 'profiles' && props.profiles.enabled()} tools={props.profiles} locale={props.locale}
        snapshot={props.snapshot} feedback={toast.message()} onToast={toast.show} onApply={info => void apply(info)}
        onEdit={id => {
          setPanel(undefined);
          props.navigate(profileHref(id));
        }}
        onClose={() => {
          toast.clear();
          setPanel(undefined);
        }} />
      <Show when={applying()}>{info =>
        <ProfileApply profile={info()} tools={props.profiles} snapshot={props.snapshot} locale={props.locale}
          onClose={() => setApplying(undefined)} onApplied={count => {
            applied(info(), count);
            setApplying(undefined);
          }} />
      }</Show>
      <Show when={edits.confirming()}>{change =>
        <Dialog open title={itemTitle(props.snapshot.items[change().name], change().name, props.locale)} closeLabel={t().close}
          onClose={edits.cancel} footer={
            <>
              <Button variant="secondary" onClick={edits.cancel}>{t().cancel}</Button>
              <Button variant="primary" onClick={edits.confirm}>{t().apply}</Button>
            </>
          }>
          <For each={descriptionLines(props.snapshot.items[change().name], props.locale)}>{line => <p>{line}</p>}</For>
        </Dialog>
      }</Show>
      <Show when={(panel() === 'profiles' && !props.profiles.enabled()) || (panel() === 'audit' && !props.tools.enabled())}>
        <Dialog open title={panel() === 'profiles' ? t().profile : t().audit} closeLabel={t().close} onClose={() => setPanel(undefined)}>
          <p role="status">{t().unavailable}</p>
        </Dialog>
      </Show>
      <Show when={panel() !== 'profiles'}><Toast message={toast.message()} /></Show>
    </>
  );
}

/** Before the first reading, or when the settings could not be read. */
export function SettingsStart(props: { failed: boolean; locale: Locale; loading: string; error: string; retry: () => void }) {
  const t = () => copy[props.locale];
  const six = Array.from({ length: 6 });
  return (
    <Show when={props.failed} fallback={
      <LoadingRegion title={t().settings} label={props.loading}>
        <div class="device-settings" aria-hidden="true">
          <div class="device-settings__nav device-settings__skeleton"><For each={six}>{() => <Skeleton shape="text" />}</For></div>
          <div class="settings-list device-settings__skeleton"><For each={six}>{() => <Skeleton shape="text" />}</For></div>
        </div>
      </LoadingRegion>
    }>
      <section class="device-settings__error" role="alert">
        <h1 class="cw-page-head__title">{props.error}</h1>
        <p>{t().loadHint}</p>
        <Button variant="primary" onClick={props.retry}>{t().retry}</Button>
      </section>
    </Show>
  );
}

function readNotice() {
  try {
    const seen = Number(localStorage.getItem(noticeKey));
    return Number.isSafeInteger(seen) ? seen : 0;
  } catch {
    return 0;
  }
}

function writeNotice(ts: number) {
  try { localStorage.setItem(noticeKey, String(ts)); } catch { /* Shown again on the next visit. */ }
  return ts;
}
