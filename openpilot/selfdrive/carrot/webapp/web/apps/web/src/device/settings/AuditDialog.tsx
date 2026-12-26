import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import type { HistoryCheck, SettingChange, SettingsSnapshot } from '@carrot/protocol';
import { Badge, Button, Dialog, IconButton, IconReset, SearchField, SelectField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { enShell, koShell, zhShell } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { LoadingDelay } from '@/shared/ui/loading';
import { createHistory, type History } from './history';
import { historyLabels, sourceLabel } from './historyLabels';
import { copy } from './labels';
import { itemTitle, needsRestart, settingValue } from './queries';
import { SettingsJson } from './SettingsJson';
import type { SettingsTools } from './tools';
import './setting-dialog.css';

const clearLabel = { ko: koShell.clear, en: enShell.clear, 'zh-Hans': zhShell.clear };
const pageSize = 60;

function RecentChanges(props: { snapshot: SettingsSnapshot; locale: Locale; history: History; open: (name: string) => void }) {
  const t = () => historyLabels[props.locale];
  const [query, setQuery] = createSignal('');
  const [source, setSource] = createSignal('');
  const [limit, setLimit] = createSignal(pageSize);
  const date = (ts: number) => new Date(ts * 1000).toLocaleString(props.locale);
  const title = (name: string) => itemTitle(props.snapshot.items[name], name, props.locale);
  const known = createMemo(() => props.history.data()?.changes.filter(entry => Object.hasOwn(props.snapshot.items, entry.name)) ?? []);
  const sources = createMemo(() => {
    const labels = new Map((props.history.data()?.sources ?? []).map(key => [sourceLabel(key, props.locale), key]));
    return [{ value: '', label: t().allSources }, ...Array.from(labels, ([label, value]) => ({ value, label }))];
  });
  const found = createMemo(() => {
    const needle = query().trim().toLowerCase();
    // Two recorded words can share one name, such as an unknown one from an older version.
    const wanted = source() && sourceLabel(source(), props.locale);
    return known().filter(entry => (!wanted || sourceLabel(entry.source, props.locale) === wanted)
      && (!needle || title(entry.name).toLowerCase().includes(needle) || entry.name.toLowerCase().includes(needle)));
  });
  const fault = (check: HistoryCheck) => check.broken_at === null ? ''
    : t().broken.replace('{count}', String(check.broken_at)) + (check.reason ? ' ' + t()[check.reason] : '');
  return (
    <div class="settings-audit__history">
      <Show when={props.history.data()} fallback={
        <Show when={props.history.status() === 'failed'} fallback={<p role="status"><Spinner size="sm" /> {t().loading}</p>}>
          <div class="app-prefs-group__actions">
            <p role="alert">{t().unavailable}</p>
            <Button size="sm" onClick={props.history.reload}>{t().retry}</Button>
          </div>
        </Show>
      }>{data => <>
        <div class="settings-audit__line">
          <Button variant="secondary" onClick={() => props.history.status() !== 'loading' && props.history.reload()}>{t().verify}</Button>
          <span role="status">
            <Show when={props.history.status() !== 'loading'} fallback={<Spinner size="sm" />}>
              <Badge tone={data().check.broken_at === null ? 'neutral' : 'danger'}>
                {data().check.broken_at === null ? t().verified.replace('{count}', String(data().check.checked))
                  : t().broken.replace('{count}', String(data().check.broken_at))}
              </Badge>
            </Show>
          </span>
        </div>
        <Show when={data().check.reason}>{reason => <p class="cw-supporting-text">{t()[reason()]}</p>}</Show>
        <Show when={!data().recorded}><p role="alert">{t().notRecorded}</p></Show>
        <For each={data().restarts}>{row =>
          <p class="cw-supporting-text">{t().restarted.replace('{date}', date(row.ts))} {fault(row.check)}</p>
        }</For>
        <SearchField value={query()} ariaLabel={t().search} placeholder={t().search} clearLabel={clearLabel[props.locale]}
          onInput={value => { setQuery(value); setLimit(pageSize); }} />
        <SelectField label={t().source} options={sources()} value={source()}
          onChange={value => { setSource(value); setLimit(pageSize); }} />
        <Show when={found().length > 0} fallback={
          <p class="cw-supporting-text" role="status">{query().trim() || source() ? t().noResults : t().empty}</p>
        }>
          <ol class="settings-audit__rows">
            <For each={found().slice(0, limit())}>{entry =>
              <li>
                <button type="button" class="settings-audit__entry" onClick={() => props.open(entry.name)}>
                  <strong>{title(entry.name)}</strong>
                  <span>{settingValue(props.snapshot, entry.name, props.locale, entry.prev)}
                    {' → '}{settingValue(props.snapshot, entry.name, props.locale, entry.next)}</span>
                  <span class="cw-supporting-text">
                    {[date(entry.ts), sourceLabel(entry.source, props.locale),
                      needsRestart(props.snapshot.items[entry.name]) && copy[props.locale].restart].filter(Boolean).join(' · ')}
                  </span>
                </button>
              </li>
            }</For>
          </ol>
          <Show when={found().length > limit()}>
            <Button size="sm" variant="secondary" onClick={() => setLimit(limit() + pageSize)}>{t().more}</Button>
          </Show>
        </Show>
      </>}</Show>
    </div>
  );
}

/** The settings of this car as one short code, compared with a saved reference. */
export function AuditDialog(props: {
  open: boolean; snapshot: SettingsSnapshot; locale: Locale; tools: SettingsTools; onClose: () => void; onItem: (name: string) => void;
  catalog: (signal: AbortSignal) => Promise<SettingsSnapshot>;
}) {
  const t = () => copy[props.locale];
  const [status, setStatus] = createSignal('');
  createEffect(() => props.open, open => {
    setStatus('');
    props.tools.setOpen(open);
  });
  const differences = createMemo(() => props.tools.audit()?.differences
    .filter((entry: SettingChange) => Object.hasOwn(props.snapshot.items, entry.name)) ?? []);
  // Reading the code can record changes made on the device, so read the history after it.
  const history = createHistory(() => {
    const revision = props.tools.audit()?.revision;
    return props.tools.hasHistory() && revision ? { key: revision } : undefined;
  });
  const reference = (ts: number, code: string | null) => (code ? t().baseline.replace('{code}', code) : t().baselineSaved)
    .replace('{date}', new Date(ts * 1000).toLocaleString(props.locale, { dateStyle: 'medium', timeStyle: 'short' }));
  async function refresh() {
    setStatus('');
    const count = await props.tools.refresh();
    if (count === undefined) return;
    setStatus(t().refreshed.replace('{count}', String(count)));
    history.reload();
  }
  return (
    <Dialog open={props.open} title={t().audit} closeLabel={t().close} onClose={props.onClose}
      headerActions={
        // Disabling it during a read would drop the focus that starts here.
        <IconButton label={t().refresh} onClick={() => !props.tools.busy() && void refresh()}><IconReset /></IconButton>
      }
    >
      <Show when={props.tools.busy()}>
        <LoadingDelay><p role="status"><Spinner size="sm" /> {t().loading}</p></LoadingDelay>
      </Show>
      <Show when={props.tools.error()}>{error =>
        <p role="alert">{error() === 'conflict' ? t().auditConflict : t().auditFailed}</p>
      }</Show>
      <Show when={props.tools.audit()}>{audit => <>
        <div class="settings-audit__line">
          <div class="settings-audit__code">
            <strong class="cw-section-title">{audit().fingerprint}</strong>
            <span class="cw-supporting-text">{t().count.replace('{count}', String(audit().count))}</span>
          </div>
          <Show when={audit().comparison === 'same'}><Badge tone="success">{t().same}</Badge></Show>
        </div>
        <div class="settings-audit__summary">
          <Show when={audit().baseline_ts}>{ts =>
            <time class="cw-supporting-text" datetime={new Date(ts() * 1000).toISOString()}>
              {reference(ts(), audit().comparison === 'same' ? null : audit().baseline_code)}
            </time>
          }</Show>
          <Show when={audit().comparison === 'missing' || audit().comparison === 'incompatible' || audit().comparison === 'unavailable'}>
            <p role="status">
              {audit().comparison === 'missing' ? t().missing : audit().comparison === 'incompatible' ? t().incompatible : t().noComparison}
            </p>
          </Show>
          <Show when={audit().comparison === 'different'}>
            <details>
              <DisclosureRow label={t().different.replace('{count}', String(differences().length))} />
              <ul class="settings-audit__rows">
                <For each={differences()}>{entry =>
                  <li>
                    <button type="button" class="settings-audit__entry" onClick={() => props.onItem(entry.name)}>
                      <strong>{itemTitle(props.snapshot.items[entry.name], entry.name, props.locale)}</strong>
                      <span>
                        {settingValue(props.snapshot, entry.name, props.locale, entry.prev)}
                        {' → '}{settingValue(props.snapshot, entry.name, props.locale, entry.next)}
                      </span>
                    </button>
                  </li>
                }</For>
              </ul>
            </details>
          </Show>
        </div>
        <Show when={audit().can_save && audit().comparison !== 'same'}>
          <Button size="sm" disabled={props.tools.busy() || !!props.tools.error()} onClick={() => {
            setStatus('');
            void props.tools.saveBaseline().then(saved => saved && setStatus(t().referenceSaved));
          }}>{t().saveBaseline}</Button>
        </Show>
      </>}</Show>
      <Show when={status()}><p role="status">{status()}</p></Show>
      <Show when={props.open}>
        <div class="settings-audit__tools">
          <Show when={props.tools.hasHistory()}>
            <details>
              <DisclosureRow label={t().history} />
              <RecentChanges snapshot={props.snapshot} locale={props.locale} history={history} open={props.onItem} />
            </details>
          </Show>
          <SettingsJson recordCopy={props.tools.recordCopy} locale={props.locale} catalog={props.catalog} busy={props.tools.busy()} />
        </div>
      </Show>
    </Dialog>
  );
}
