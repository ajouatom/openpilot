import { createMemo, For, Show } from 'solid-js';
import type { SettingChange, SettingsSnapshot } from '@carrot/protocol';
import { Badge, Button, Dialog, IconButton, IconReset, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { copy } from './labels';
import { catalogLinks, itemTitle, settingValue } from './queries';
import { SettingsJson } from './SettingsJson';
import type { SettingsTools } from './tools';

export function AuditDialog(props: {
  snapshot: SettingsSnapshot; locale: Locale; tools: SettingsTools; onClose: () => void;
  catalog: (signal: AbortSignal) => Promise<SettingsSnapshot>;
}) {
  const t = () => copy[props.locale];
  const links = createMemo(() => catalogLinks(props.snapshot));
  const known = (entry: SettingChange) => Object.hasOwn(props.snapshot.items, entry.name);
  const differences = createMemo(() => props.tools.audit()?.differences.filter(known) ?? []);
  const history = createMemo(() => props.tools.audit()?.history.filter(known) ?? []);
  const date = (ts: number) => new Date(ts * 1000).toLocaleString(props.locale);
  const source = (key: string) => key === 'web_ui' ? t().web : key === 'device' ? t().device
    : key === 'profile' ? t().profile : key === 'voice_assistant' ? t().voiceAssistant : t().unavailable;
  const changes = (entries: SettingChange[], timestamps: boolean) => (
    <ol class="app-sheet-list app-sheet-list--compact">
      <For each={entries}>{entry =>
        <li>
          <a class="app-sheet-option" href={links().get(entry.name)}>
            <div class="app-prefs-group">
              <span class="app-sheet-option__title">{itemTitle(props.snapshot.items[entry.name], entry.name, props.locale)}</span>
              <span class="cw-supporting-text">
                <span class="cw-visually-hidden">{t().previous} </span>
                {settingValue(props.snapshot, entry.name, props.locale, entry.prev)}
                <span aria-hidden="true"> → </span>
                <span class="cw-visually-hidden"> {t().next} </span>
                {settingValue(props.snapshot, entry.name, props.locale, entry.next)}
              </span>
              <Show when={timestamps}>
                <span class="cw-supporting-text">{date(entry.ts)} · {source(entry.source)}</span>
              </Show>
            </div>
          </a>
        </li>
      }</For>
    </ol>
  );
  return (
    <Dialog open backBehavior="route" title={t().audit} closeLabel={t().close} onClose={props.onClose}
      headerActions={
        <IconButton label={t().refresh} disabled={props.tools.busy()} onClick={() => void props.tools.refresh()}>
          <IconReset />
        </IconButton>
      }
      footer={props.tools.audit()?.can_save && (
        <Button size="sm" disabled={props.tools.busy() || !!props.tools.error()} onClick={() => void props.tools.saveBaseline()}>
          {t().saveBaseline}
        </Button>
      )}
    >
      <Show when={props.tools.busy()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
      <Show when={props.tools.error()}>{error =>
        <p role="alert">{error() === 'conflict' ? t().auditConflict : t().auditFailed}</p>
      }</Show>
      <Show when={props.tools.audit()}>{audit =>
        <>
          <section class="app-prefs-group">
            <div class="app-prefs-group__actions">
              <strong class="cw-section-title">{audit().fingerprint}</strong>
              <span class="cw-supporting-text">{t().count.replace('{count}', String(audit().count))}</span>
              <Show when={audit().comparison === 'same'}><Badge tone="success">{t().same}</Badge></Show>
            </div>
            <Show when={audit().baseline_code || audit().baseline_ts != null}>
              <p class="cw-supporting-text">
                {t().baseline} {audit().comparison !== 'same' && audit().baseline_code}
                <Show when={audit().baseline_ts}>{ts => ' · ' + date(ts())}</Show>
              </p>
            </Show>
            <Show when={audit().comparison !== 'same'}>
              <p role="status">
                {audit().comparison === 'unavailable' ? t().noComparison : t()[audit().comparison]}
                <Show when={audit().comparison === 'different'}> · {differences().length}</Show>
              </p>
            </Show>
            <Show when={audit().comparison === 'different' && differences().length > 0}>
              {changes(differences(), false)}
            </Show>
          </section>
          <Show when={audit().history_available && history().length > 0} fallback={
            <p class="cw-supporting-text">{audit().history_available ? t().emptyHistory : t().noHistory}</p>
          }>
            <details>
              <DisclosureRow label={t().history} count={String(history().length)} />
              {changes(history(), true)}
            </details>
          </Show>
        </>
      }</Show>
      <SettingsJson recordCopy={props.tools.recordCopy} locale={props.locale} catalog={props.catalog} busy={props.tools.busy()} />
    </Dialog>
  );
}
