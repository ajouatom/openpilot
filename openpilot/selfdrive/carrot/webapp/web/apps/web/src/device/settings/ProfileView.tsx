import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import type { ProfileDetail, ProfileInfo, SettingsSnapshot } from '@carrot/protocol';
import { Badge, Button, SearchField, SegmentedControl, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DetailHeader } from '@/shared/ui/detail-header';
import { LoadingDelay } from '@/shared/ui/loading';
import { copy } from './labels';
import { profileLabels } from './profileLabels';
import type { ProfileTools } from './profiles';
import { catalogLinks, groupedNames, itemTitle, searchSettings, visible } from './queries';
import { SectionHeading, SettingRow } from './SettingRows';
import type { SettingsTools } from './tools';
import { validValue, type Value } from './ValueField';

/** The open profile. A change shows at once and is saved to the profile, never to the device. */
export function createProfileEdits(
  props: { tools: ProfileTools; snapshot: SettingsSnapshot }, id: () => string | undefined, paused: () => boolean,
) {
  const [edited, setEdited] = createSignal<{ id: string; values: Record<string, Value> }>();
  const info = () => props.tools.index()?.profiles.find(row => row.id === id());
  // Applying another profile reads that one. Keep the rows of this profile in place.
  const detail = createMemo<ProfileDetail | undefined>(previous => {
    const data = props.tools.detail();
    return data?.id === id() ? data : previous?.id === id() ? previous : undefined;
  });
  createEffect(() => !!info() && detail()?.revision !== props.tools.index()?.revision && !paused()
    && !props.tools.busy() && !props.tools.error() && id(), wanted => {
    if (wanted) void props.tools.preview(wanted);
  });
  const disabled = () => !props.tools.index()?.can_manage || !!props.tools.error();
  const pending = () => {
    const own = edited();
    return own?.id === id() ? own?.values : undefined;
  };
  return {
    get id() { return id() ?? ''; },
    get name() { return info()?.name ?? ''; },
    info, detail, disabled,
    value: (name: string): Value | undefined => pending()?.[name] ?? detail()?.values[name],
    editable: (name: string) => {
      const saved = detail()?.values[name];
      return !disabled() && saved !== undefined && validValue(props.snapshot.items[name], name, saved);
    },
    async set(name: string, value: Value) {
      const target = id();
      if (!target || disabled() || !validValue(props.snapshot.items[name], name, value)) return false;
      setEdited({ id: target, values: { ...pending(), [name]: value } });
      const saved = await props.tools.edit(target, name, value);
      setEdited(previous => {
        if (!saved || previous?.id !== target) return undefined;
        const { [name]: shown, ...rest } = previous.values;
        return { id: target, values: shown === value ? rest : previous.values };
      });
      return saved;
    },
  };
}
export type ProfileEdits = ReturnType<typeof createProfileEdits>;

export function ProfileView(props: {
  profile: ProfileEdits; tools: ProfileTools; settings: SettingsTools; snapshot: SettingsSnapshot; locale: Locale; compact: boolean;
  open: (name: string) => void; apply: (profile: ProfileInfo) => void; back: () => void;
}) {
  const t = () => profileLabels[props.locale];
  const common = () => copy[props.locale];
  const [query, setQuery] = createSignal('');
  const [filter, setFilter] = createSignal<'all' | 'changed'>('all');
  let action!: HTMLDivElement;
  const listed = createMemo(() => [...catalogLinks(props.snapshot).keys()].filter(name =>
    visible(props.snapshot.items[name]) && Object.hasOwn(props.profile.detail()?.values ?? {}, name)));
  const changed = (name: string) => props.profile.value(name) !== props.snapshot.items[name].default;
  const differing = createMemo(() => listed().filter(changed));
  const matches = createMemo(() => query().trim()
    ? new Set(searchSettings(props.snapshot, query(), props.locale).map(row => row.name)) : undefined);
  const groups = createMemo(() => groupedNames(props.snapshot,
    (filter() === 'changed' ? differing() : listed()).filter(name => matches()?.has(name) ?? true), props.locale));
  const children = createMemo(() => {
    const rows = new Map<string, { name: string; title: string }[]>();
    for (const name of catalogLinks(props.snapshot).keys()) {
      const item = props.snapshot.items[name];
      if (item.detail_parent && !item.search_only) rows.set(item.detail_parent,
        [...(rows.get(item.detail_parent) ?? []), { name, title: itemTitle(item, name, props.locale) }]);
    }
    return rows;
  });
  const actions = () => (
    <div class="profile-view__action" ref={action} tabindex="-1">
      <Show when={props.profile.info()}>{info =>
        <Show when={info().active && info().matches} fallback={
          <Button variant="primary" size="sm" aria-label={t().applyNow} disabled={props.profile.disabled() || !props.profile.detail()}
            onClick={() => {
              // Applying replaces the button. Keep the keyboard in the header.
              action.focus({ preventScroll: true });
              props.apply(info());
            }}>{t().apply}</Button>
        }><Badge tone="accent">{t().active}</Badge></Show>
      }</Show>
    </div>
  );
  return (
    <div class="profile-view">
      <Show when={props.compact} fallback={
        <div class="device-settings__heading"><h2 class="cw-section-title">{props.profile.name}</h2>{actions()}</div>
      }>
        <DetailHeader title={props.profile.name || common().profile} back={props.back} backLabel={t().back}>{actions()}</DetailHeader>
      </Show>
      <Show when={props.tools.error()}>{error =>
        <div class="app-prefs-group__actions">
          <p role="alert">{t()[error()]}</p>
          <Button size="sm" disabled={props.tools.busy()} onClick={() => void props.tools.refresh()}>{common().refresh}</Button>
        </div>
      }</Show>
      <p class="cw-supporting-text profile-view__hint">{t().hint}</p>
      <Show when={props.profile.detail()} fallback={
        <Show when={!props.tools.error()}>
          <Show when={props.tools.index() && !props.tools.busy() && !props.profile.info()} fallback={
            <LoadingDelay><p role="status"><Spinner size="sm" /> {common().loading}</p></LoadingDelay>
          }><p class="device-settings__empty">{t().missing}</p></Show>
        </Show>
      }>
        <div class="profile-view__toolbar">
          <SearchField ariaLabel={t().search} placeholder={t().search} clearLabel={t().clear} value={query()} onInput={setQuery} />
          <SegmentedControl ariaLabel={t().title} value={filter()} onChange={next => setFilter(next === 'changed' ? 'changed' : 'all')}
            options={[
              { value: 'all', label: t().all + ' (' + listed().length + ')' },
              { value: 'changed', label: t().changed + ' (' + differing().length + ')' },
            ]} />
        </div>
        <Show when={groups().length > 0} fallback={
          <p class="device-settings__empty" role="status">{query().trim() ? t().noResults : t().emptyChanged}</p>
        }>
          <div class="device-settings__sections">
            <For each={groups()} keyed={group => group.title}>{group =>
              <section class="device-settings__section">
                <SectionHeading title={group().title} count={group().names.length} compact={props.compact} />
                <div class="settings-list">
                  <For each={group().names}>{name =>
                    <SettingRow name={name} snapshot={props.snapshot} locale={props.locale} tools={props.settings}
                      open={props.open} links={children().get(name)} value={props.profile.value(name)}
                      editable={props.profile.editable(name)} change={next => void props.profile.set(name, next)} />
                  }</For>
                </div>
              </section>
            }</For>
          </div>
        </Show>
      </Show>
    </div>
  );
}
