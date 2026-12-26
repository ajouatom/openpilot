import { createMemo, createSignal, For, onSettled, Show } from 'solid-js';
import type { ProfileInfo, SettingsSnapshot } from '@carrot/protocol';
import { Button, Checkbox, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import { copy } from './labels';
import { profileLabels, profileName } from './profileLabels';
import type { ProfileTools } from './profiles';
import { itemTitle, needsRestart, settingValue } from './queries';

/** Review what a profile would change, choose, then apply. Only settings that failed are offered again. */
export function ProfileApply(props: {
  profile: ProfileInfo; tools: ProfileTools; snapshot: SettingsSnapshot; locale: Locale;
  onClose: () => void; onApplied: (count: number) => void;
}) {
  const t = () => profileLabels[props.locale];
  const common = () => copy[props.locale];
  const detail = () => {
    const data = props.tools.detail();
    return data?.id === props.profile.id ? data : undefined;
  };
  const result = () => props.tools.result();
  const [excluded, setExcluded] = createSignal<string[]>([]);
  const [applied, setApplied] = createSignal(0);
  onSettled(() => props.tools.clearResult);
  const changes = createMemo(() => {
    const data = detail();
    return data ? Object.keys(data.values).filter(name => Object.hasOwn(props.snapshot.items, name)
      && data.current[name] !== data.values[name] && (!result() || result()?.failed.includes(name))) : [];
  });
  const checked = createMemo(() => changes().filter(name => !excluded().includes(name)));
  const disabled = () => !props.tools.index()?.can_manage || props.tools.busy() || !!props.tools.error() || !!result()?.incomplete;
  const title = (name: string) => {
    const label = (id: string) => itemTitle(props.snapshot.items[id], id, props.locale);
    return changes().some(other => other !== name && label(other) === label(name)) ? label(name) + ' · ' + name : label(name);
  };
  const display = (name: string, value: number | string) => settingValue(props.snapshot, name, props.locale, value);
  const submit = async () => {
    if (disabled() || !checked().length) return;
    const before = applied();
    const outcome = await props.tools.apply(checked());
    if (!outcome) return;
    const total = before + outcome.applied.length;
    setApplied(total);
    // A missing history entry must be read before this closes.
    if (!outcome.failed.length && !outcome.history_failed) props.onApplied(total);
  };
  return (
    <Dialog open class="profile-apply" title={t().applyNow} closeLabel={common().close} onClose={() => !props.tools.busy() && props.onClose()} footer={
      <>
        <Button variant="secondary" disabled={props.tools.busy()} onClick={props.onClose}>
          {changes().length ? common().cancel : common().close}
        </Button>
        <Show when={changes().length > 0}>
          <Button variant="primary" disabled={disabled() || !checked().length} onClick={submit}>
            {result()?.failed.length ? t().retry : t().apply}
          </Button>
        </Show>
      </>
    }>
      <Show when={props.tools.busy()}><LoadingDelay><p role="status"><Spinner size="sm" /> {common().loading}</p></LoadingDelay></Show>
      <Show when={props.tools.error()}>{error => <p role="alert">{t()[error()]}</p>}</Show>
      <Show when={detail()}>{data => <>
        <p class="profile-message" role={result() ? 'status' : undefined}>
          {changes().length || !result()
            ? t().applyConfirm.replace('{count}', String(checked().length)).replace('{name}', () => profileName(props.profile, props.locale))
            : t().partial.replace('{count}', String(applied()))}
        </p>
        <Show when={result()?.failed.length}>{failed =>
          <p role="alert">{t().partial.replace('{count}', String(applied()))} · {t().applyFailed.replace('{count}', String(failed()))}</p>
        }</Show>
        <Show when={result()?.history_failed}><p role="alert">{t().historyFailed}</p></Show>
        <Show when={data().skipped > 0}><p class="cw-supporting-text">{t().skipped.replace('{count}', String(data().skipped))}</p></Show>
        <Show when={changes().length > 0}>
          <div class="profile-changes">
            <Checkbox label={t().selectAll} checked={checked().length === changes().length} disabled={disabled()}
              indeterminate={checked().length > 0 && checked().length < changes().length}
              description={t().selected.replace('{selected}', String(checked().length)).replace('{total}', String(changes().length))}
              onChange={all => setExcluded(all ? [] : changes())} />
            <For each={changes()}>{name =>
              <Checkbox label={title(name)} checked={!excluded().includes(name)} disabled={disabled()}
                description={[display(name, data().current[name]) + ' → ' + display(name, data().values[name]),
                  needsRestart(props.snapshot.items[name]) && common().restart].filter(Boolean).join(' · ')}
                onChange={check => setExcluded(prev => check ? prev.filter(key => key !== name) : [...prev, name])} />
            }</For>
          </div>
        </Show>
      </>}</Show>
    </Dialog>
  );
}
