import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import { Badge, Button, Dialog, IconButton, IconReset, SearchField, SelectField } from '@carrot/ui';
import {
  catalogSignal, fingerprint, formatSettingValue, historySource, itemTitle, pendingDeviceValue,
  readBaseline, refreshDeviceValues, requiresRestart, saveBaseline, settingsHistory,
  settingsValues, simulateDriveModeChange, verifyStoredHistory, type Baseline,
} from '@/entities/settings-catalog';
import { locale, t } from '@/shared/i18n';
import { DisclosureRow } from '@/shared/ui/disclosure-row';

const HISTORY_PAGE_SIZE = 60;

export function SettingAuditDialog(props: { open: boolean; onClose: () => void; onItem: (name: string) => void }) {
  const [baseline, setBaseline] = createSignal<Baseline | null>(null);
  const [verification, setVerification] = createSignal<ReturnType<typeof verifyStoredHistory> | null>(null);
  const [busy, setBusy] = createSignal(false);
  const [status, setStatus] = createSignal('');
  const [filter, setFilter] = createSignal('');
  const [source, setSource] = createSignal('');
  const [limit, setLimit] = createSignal(HISTORY_PAGE_SIZE);
  const summary = createMemo(() => props.open ? fingerprint(settingsValues()) : null);
  const changes = createMemo(() => {
    const base = baseline();
    return base ? Object.entries(settingsValues()).filter(([name, value]) => base.values[name] !== value) : [];
  });
  const baselineLabel = (base: Baseline) => {
    const date = new Date(base.ts * 1000).toLocaleString(locale(), { dateStyle: 'medium', timeStyle: 'short' });
    return changes().length
      ? t('settingDepthBaselineDate', { code: base.fingerprint, date })
      : t('settingDepthSavedAt', { date });
  };
  const history = createMemo(() => {
    const catalog = catalogSignal();
    const needle = filter().toLowerCase().trim();
    return settingsHistory().flatMap((record) => {
      const item = catalog?.itemByName[record.name];
      if (!item || (source() && record.source !== source())) return [];
      const title = itemTitle(item, locale());
      if (needle && ![title, record.name].some((field) => field.toLowerCase().includes(needle))) return [];
      return [{ item, record, title }];
    });
  });
  const sources = () => [{ value: '', label: t('settingDepthAll') }, ...Array.from(
    new Set(settingsHistory().map((entry) => entry.source)), (value) => ({ value, label: historySource(value) }),
  )];
  createEffect(() => props.open, (open) => {
    if (!open) return;
    setFilter('');
    setSource('');
    setLimit(HISTORY_PAGE_SIZE);
    setStatus('');
    setBaseline(readBaseline(settingsValues()));
    setVerification(verifyStoredHistory());
  });
  const refresh = async () => {
    setBusy(true);
    try {
      const count = await refreshDeviceValues();
      setStatus(t('settingDepthRefreshed', { count }));
      setVerification(verifyStoredHistory());
    } catch {
      setStatus(t('settingsLoadError'));
    } finally { setBusy(false); }
  };
  return (
    <Dialog
      class="settings-audit" open={props.open} title={t('settingDepthCode')} closeLabel={t('close')} onClose={props.onClose}
      headerActions={
        <IconButton label={t('settingDepthRefresh')} disabled={busy()} onClick={() => void refresh()}>
          <IconReset />
        </IconButton>
      }
    >
      <div class="settings-audit__line">
        <div class="settings-audit__code">
          <strong class="cw-section-title">{summary()?.fingerprint}</strong>
          <span class="cw-supporting-text">{t('settingsCategoryCount', { count: summary()?.count ?? 0 })}</span>
        </div>
        <Show when={baseline() && !changes().length}>
          <Badge tone="success">{t('settingDepthSame')}</Badge>
        </Show>
      </div>
      <Show when={baseline()} fallback={<p role="alert">{t('settingDepthStoreError')}</p>}>
        {(base) => (
          <div class="settings-audit__summary">
            <time class="cw-supporting-text" datetime={new Date(base().ts * 1000).toISOString()}>{baselineLabel(base())}</time>
            <Show when={changes().length}>
              <details>
                <DisclosureRow label={t('settingDepthChanged', { count: changes().length })} />
                <ul class="settings-audit__rows">
                  <For each={changes()}>{([name, current]) => {
                    const item = () => catalogSignal()?.itemByName[name];
                    const previous = base().values[name];
                    return (
                      <li>
                        <Show when={item()} fallback={<span>{name} · {previous ?? '–'} → {current}</span>}>
                          {(setting) => (
                            <button type="button" class="settings-audit__entry" onClick={() => props.onItem(name)}>
                              <strong>{itemTitle(setting(), locale())}</strong>
                              <span>
                                {previous == null ? '–' : formatSettingValue(setting(), previous, locale())}
                                {' → '}{formatSettingValue(setting(), current, locale())}
                              </span>
                            </button>
                          )}
                        </Show>
                      </li>
                    );
                  }}</For>
                </ul>
              </details>
            </Show>
          </div>
        )}
      </Show>
      <Show when={!baseline() || changes().length > 0}>
        <Button size="sm" disabled={busy()} onClick={() => {
          const saved = saveBaseline(settingsValues());
          setBaseline(saved);
          setStatus(saved ? t('settingDepthBaselineSaved') : '');
        }}>{t('settingDepthBaseline')}</Button>
      </Show>
      <Show when={status()}><p role="status">{status()}</p></Show>
      <Show when={pendingDeviceValue() !== null}><span role="status">{t('settingDepthStaged')}</span></Show>
      <Show when={props.open}>
        <div class="settings-audit__tools">
          <details>
            <DisclosureRow label={t('settingDepthHistory')} />
            <div class="settings-audit__history">
              <div class="settings-audit__line">
                <Button variant="secondary" onClick={() => setVerification(verifyStoredHistory())}>{t('settingDepthVerify')}</Button>
                <Show when={verification()}>{(check) => (
                  <span role="status">
                    <Badge tone={check().valid ? 'neutral' : 'danger'}>
                      {check().valid ? t('settingDepthVerified', { count: check().checked }) : t('settingDepthBroken', { count: (check().broken_at ?? 0) + 1 })}
                    </Badge>
                  </span>
                )}</Show>
              </div>
              <SearchField value={filter()} ariaLabel={t('settingDepthFilter')} placeholder={t('settingDepthFilter')} clearLabel={t('clear')} onInput={setFilter} />
              <SelectField label={t('settingDepthSource')} options={sources()} value={source()} onChange={setSource} />
              <Show
                when={history().length}
                fallback={
                  <p class="cw-supporting-text" role="status">
                    {t(filter().trim() || source() ? 'paletteNoResults' : 'settingsHistoryEmpty')}
                  </p>
                }
              >
                <ol class="settings-audit__rows">
                  <For each={history().slice(0, limit())}>
                    {({ record, item, title }) => (
                      <li>
                        <button class="settings-audit__entry" type="button" onClick={() => props.onItem(item.name)}>
                          <strong>{title}</strong>
                          <span>{formatSettingValue(item, record.previous, locale())} → {formatSettingValue(item, record.next, locale())}</span>
                          <span class="cw-supporting-text">
                            {new Date(record.ts * 1000).toLocaleString(locale())} · {historySource(record.source)}
                            {requiresRestart(item) ? ' · ' + t('settingDepthRestart') : ''}
                          </span>
                        </button>
                      </li>
                    )}
                  </For>
                </ol>
                <Show when={history().length > limit()}>
                  <Button size="sm" variant="secondary" onClick={() => setLimit(limit() + HISTORY_PAGE_SIZE)}>{t('settingDepthSeeMore')}</Button>
                </Show>
              </Show>
            </div>
          </details>
          <details>
            <DisclosureRow label={t('settingDepthSimulation')} />
            <p class="cw-supporting-text">{t('settingDepthLocal')}</p>
            <Button variant="secondary" disabled={busy() || pendingDeviceValue() !== null}
              onClick={simulateDriveModeChange}>{t('settingDepthDemo')}</Button>
          </details>
        </div>
      </Show>
    </Dialog>
  );
}
