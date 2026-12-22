import { createMemo, createSignal, For, Show } from 'solid-js';
import type { SettingsSnapshot } from '@carrot/protocol';
import { Button, Checkbox, SearchField, SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { profileLabels } from './profileLabels';
import { optionLabels } from './profileOptionLabels';
import type { ProfileTools } from './profiles';
import { itemTitle, settingValue } from './queries';
import { ValueField, type Value } from './ValueField';

type ProfileContext = { tools: ProfileTools; locale: Locale; snapshot: SettingsSnapshot };

// Share one selection between the scrollable options and the fixed dialog actions.
export function createProfileSelection(props: ProfileContext, mode: () => 'edit' | 'apply' | undefined, back: () => void) {
  const edit = () => mode() === 'edit';
  const detail = () => props.tools.detail();
  const result = () => props.tools.result();
  const disabled = () => !props.tools.index()?.can_manage || props.tools.busy() || !!props.tools.error() || !!result()?.incomplete;
  const [draft, setDraft] = createSignal<Record<string, Value>>({});
  const [excluded, setExcluded] = createSignal<string[]>([]);
  const names = createMemo(() => Object.keys(detail()?.values ?? {}).filter(name => Object.hasOwn(props.snapshot.items, name)));
  const changed = createMemo(() => Object.fromEntries(Object.entries(draft()).filter(([name, value]) =>
    value !== detail()?.values[name])));
  const changes = createMemo(() => {
    const data = detail();
    return data ? names().filter(name => data.current[name] !== data.values[name]
      && (!result() || result()?.failed.includes(name))) : [];
  });
  const checked = createMemo(() => changes().filter(name => !excluded().includes(name)));
  const count = () => edit() ? Object.keys(changed()).length : checked().length;
  const submit = async () => {
    const data = detail();
    if (!data || disabled() || !count()) return;
    if (!edit()) return props.tools.apply(checked());
    if (await props.tools.mutate({ action: 'edit', id: data.id, values: changed() })) back();
  };

  function reset() {
    setDraft({});
    setExcluded([]);
  }

  const actions = () => (
    <>
      <Button size="sm" variant="ghost" disabled={props.tools.busy()} onClick={back}>{profileLabels[props.locale].back}</Button>
      <Show when={edit() || changes().length > 0}>
        <Button variant="primary" size="sm" disabled={disabled() || !count()} onClick={submit}>
          {edit() ? optionLabels[props.locale].save : optionLabels[props.locale].apply}
        </Button>
      </Show>
    </>
  );
  return { names, disabled, result, edit, draft, setDraft, excluded, setExcluded, changed, changes, count, actions, reset };
}

export function ProfileOptions(props: ProfileContext & { selection: ReturnType<typeof createProfileSelection> }) {
  const { names, disabled, result, edit, draft, setDraft, excluded, setExcluded, changed, changes, count } = props.selection;
  const t = () => optionLabels[props.locale];
  const display = (name: string, value: Value) => settingValue(props.snapshot, name, props.locale, value);
  return (
    <Show when={props.tools.detail()}>{detail => {
      const labels = createMemo(() => {
        const titles = names().map(name => itemTitle(props.snapshot.items[name], name, props.locale));
        const seen = new Set<string>();
        const duplicates = new Set<string>();
        for (const title of titles) {
          if (seen.has(title)) duplicates.add(title);
          seen.add(title);
        }
        return new Map(names().map((name, i) => [name, duplicates.has(titles[i]) ? titles[i] + ' · ' + name : titles[i]]));
      });
      const title = (name: string) => labels().get(name) ?? name;
      const [query, setQuery] = createSignal('');
      const [choice, setChoice] = createSignal('');
      const options = createMemo(() => {
        const terms = query().trim().toLowerCase().split(/\s+/);
        return names().filter(name => {
          const text = (title(name) + ' ' + name).toLowerCase();
          return terms.every(term => text.includes(term));
        }).map(value => ({ value, label: title(value) }));
      });
      const selected = createMemo(() => options().some(o => o.value === choice()) ? choice() : options()[0]?.value);
      return (
        <div class="app-prefs-group">
          <Show when={detail().skipped > 0}><p class="cw-supporting-text">{t().skipped} · {detail().skipped}</p></Show>
          <Show when={edit()}>
            <p class="cw-supporting-text">{t().hint}</p>
            <SearchField ariaLabel={t().search} placeholder={t().search} clearLabel={t().clear}
              value={query()} onInput={setQuery} />
            <Show when={selected()} fallback={<p role="status">{t().empty}</p>}>
              <SelectField label={t().setting} value={selected()} options={options()} disabled={disabled()} onChange={setChoice} />
              <Show keyed when={selected()}>{name => <>
                <p class="cw-supporting-text">
                  {display(name, detail().values[name])}
                  <Show when={Object.hasOwn(changed(), name)}> → {display(name, changed()[name])}</Show>
                </p>
                <div class="app-prefs-group__actions">
                  <ValueField name={name} label={title(name)} locale={props.locale} snapshot={props.snapshot}
                    disabled={disabled()} original={detail().values[name]} value={draft()[name] ?? detail().values[name]}
                    change={value => setDraft(prev => ({ ...prev, [name]: value }))} />
                </div>
              </>}</Show>
            </Show>
            <p class="cw-supporting-text" role="status">{t().changed} · {count()}</p>
          </Show>
          <Show when={!edit()}>
            <Show when={result()}>{outcome =>
              <p role="status">
                {t().applied} · {outcome().applied.length}
                <Show when={outcome().failed.length > 0}>
                  {' · '}{t().failed} · {outcome().failed.length} ({outcome().failed.map(title).join(', ')})
                </Show>
              </p>
            }</Show>
            <Show when={!result() && !changes().length}><p role="status">{t().same}</p></Show>
          </Show>
          <Show when={!edit() && changes().length > 0}>
            <Checkbox label={t().selectAll} checked={count() === changes().length} disabled={disabled()}
              indeterminate={count() > 0 && count() < changes().length}
              description={t().selected + ' ' + count() + ' / ' + changes().length}
              onChange={all => setExcluded(all ? [] : changes())} />
            <For each={changes()}>{name =>
              <Checkbox label={title(name)} checked={!excluded().includes(name)} disabled={disabled()}
                description={display(name, detail().current[name]) + ' → ' + display(name, detail().values[name])}
                onChange={check => setExcluded(prev => check ? prev.filter(key => key !== name) : [...prev, name])} />
            }</For>
          </Show>
        </div>
      );
    }}</Show>
  );
}
