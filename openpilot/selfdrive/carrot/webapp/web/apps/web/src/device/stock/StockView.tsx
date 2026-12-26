import { createMemo, For, Show } from 'solid-js';
import type { Capabilities, StockNetwork } from '@carrot/protocol';
import { Button, IconChevronRight, SelectField, Switch, Toast } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
import type { Locale } from '@/shared/lib/shell-copy';
import { deviceGroups } from '@/shared/lib/stock-copy';
import { createToast } from '@/shared/lib/toast';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import { sshKeysHref } from '../menus';
import { labels, type Labels } from './labels';
import { createStockSource } from './source';
import { StockControls } from './StockControls';
import { createStockPower } from '../power';
import { StockDetails } from './StockDetails';
import './stock.css';

const identity = ['DongleId', 'HardwareSerial', 'DevicePosition'] as const;
const software = ['Version', 'GitBranch', 'GitCommit', 'LastUpdateTime'] as const;
type InfoKey = (typeof identity)[number] | (typeof software)[number];

// The updater stores UTC without a zone.
function localTime(value: string | undefined, locale: Locale) {
  const date = new Date(value && !/(Z|[+-]\d\d:?\d\d)$/.test(value) ? value.replace(' ', 'T') + 'Z' : value ?? '');
  return Number.isNaN(date.getTime()) ? value : date.toLocaleString(locale, { dateStyle: 'medium', timeStyle: 'short' });
}

function Info(props: { keys: readonly InfoKey[]; data: Record<string, string>; t: Labels; locale: Locale }) {
  return (
    <For each={props.keys}>{key =>
      <Row label={key === 'Version' ? props.t.dvVersion : props.t[key]}>
        <span class="system-row__side">{(key === 'LastUpdateTime' ? localTime(props.data[key], props.locale) : props.data[key]) || props.t.unavailable}</span>
      </Row>
    }</For>
  );
}

function LinkRow(props: { href: string; title: string }) {
  return (
    <li>
      <a class="system-row system-row--link" href={props.href}>
        <span class="system-row__copy"><strong class="system-row__title">{props.title}</strong></span>
        <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
      </a>
    </li>
  );
}

function Network(props: { data: StockNetwork; t: Labels }) {
  return (
    <>
      <For each={props.data.networks} fallback={<li class="system-row cw-supporting-text">{props.t.noNetworks}</li>}>
        {wifi =>
          <Row label={wifi.ssid || props.t.dvHidden}>
            <span class="system-row__side">
              {wifi.connected ? props.t.dvConnected : props.t.dvDisconnected}
              <br />
              {wifi.security && wifi.security !== '--' ? props.t.secure : props.t.dvOpen}
              <Show when={wifi.signal != null}> ({wifi.signal}%)</Show>
            </span>
          </Row>
        }
      </For>
      <Row label={props.t.sim}><span class="system-row__side">{props.data.sim_state || props.t.unavailable}</span></Row>
      <Row label={props.t.ip}><span class="system-row__side">{props.data.ipv4 || props.t.unavailable}</span></Row>
      <For each={['hotspot', 'roaming', 'metered'] as const}>{key =>
        <Row label={props.t[key]}>
          <Show when={props.data[key] != null} fallback={<span class="system-row__side">{props.t.unavailable}</span>}>
            <Switch label={props.t[key]} checked={props.data[key] === true} disabled onChange={() => {}} />
          </Show>
        </Row>
      }</For>
      <Row label={props.t.apn}>
        <span class="system-row__side">
          {props.data.apn == null ? props.t.unavailable : props.data.apn || props.t.apnAuto}
        </span>
      </Row>
    </>
  );
}

export function StockView(props: {
  href: string; locale: Locale; features: Capabilities | undefined; navigate: (href: string, replace?: boolean) => void;
  changeLocale: (locale: Locale) => void;
}) {
  const toast = createToast();
  const t = () => labels[props.locale];
  const group = createMemo(() => {
    const id = new URL(props.href, location.origin).searchParams.get('group');
    return deviceGroups.find(group => group.id === id)?.id ?? 'device';
  });
  const source = createStockSource(() => props.features, group);
  const power = createStockPower({
    get locale() { return props.locale; }, get features() { return props.features; },
    get disabled() { return source.busy(); },
  });
  const editableGroup = () => {
    const id = group();
    return id === 'network' || id === 'software' ? undefined : id;
  };
  const feedback = () => {
    const result = source.result();
    return source.busy() ? group() === 'network' ? t().rescanning : t().saving : result ? t()[result] : '';
  };
  // A saved control already shows its new value. Only a problem needs a visible line.
  const quiet = () => source.busy() ? group() !== 'network' : !source.result() || source.result() === 'saved';
  // The source saves one change at a time. Another setting waits for its turn, a second tap on the same one is dropped.
  const waiting = new Set<string>();
  let queue = Promise.resolve();
  function save(...change: Parameters<typeof source.save>) {
    const { key } = change[0];
    if (waiting.has(key)) return;
    waiting.add(key);
    queue = queue.then(() => write(...change)).finally(() => waiting.delete(key));
  }
  async function write(...[shown, value, confirmed]: Parameters<typeof source.save>) {
    // The reads between two saves replace the list, so look the setting up again.
    const control = source.snapshot()?.controls.find(item => item.key === shown.key);
    if (!control || control.version !== shown.version) return;
    await source.save(control, value, confirmed);
    if (source.result() !== 'saved') return;
    if (confirmed) toast.show(t().done.replace('{action}', t()[`dv${control.key}` as 'dvAdbEnabled']));
    if (control.key !== 'LanguageSetting') return;
    if (value === 'ko' || value === 'en') props.changeLocale(value);
    else if (value.startsWith('zh')) props.changeLocale('zh-Hans');
    toast.show(t().dvPending);
  }
  return (
    <section class="stock-panel" aria-label={t().dvGroup}>
      <SelectField label={t().dvGroup} value={group()}
        options={deviceGroups.map(({ id, title }) => ({ value: id, label: t()[title] }))}
        onChange={id => props.navigate('/system/device?group=' + id, true)} />
      <Show when={source.status() === 'loading'}><LoadingRows label={t().loading} /></Show>
      <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().error}</p>
          <Button size="sm" variant="secondary" onClick={() => source.retry()}>{t().retry}</Button>
        </div>
      </Show>
      <Show when={source.status() === 'ready'}>
        <Show when={!editableGroup()}>
          <div class="stock-panel__bar">
            <p class="cw-supporting-text">{t().dvReadOnly}</p>
            <Show when={group() === 'network' && source.canRescan()}>
              <Button size="sm" variant="secondary" disabled={source.busy()} onClick={() => void source.rescan()}>{t().rescan}</Button>
            </Show>
          </div>
        </Show>
        <ul class="system-list preference-list">
          <Show when={group() === 'network' && source.network()}>{network =>
            <Network data={network()} t={t()} />
          }</Show>
          <Show when={source.snapshot()}>{data =>
            <>
              <Show when={group() === 'device'}><Info keys={identity} data={data().identity} t={t()} locale={props.locale} /></Show>
              <Show when={group() === 'software'}>
                <Info keys={software} data={data().software} t={t()} locale={props.locale} />
                <LinkRow href="/system/update" title={t().update} />
                <power.Rows actions={['uninstall']} />
              </Show>
              <Show when={group() === 'developer'}>
                <LinkRow href={sshKeysHref} title={t().sshKeys} />
              </Show>
              <Show keyed when={editableGroup()}>{id =>
                <StockControls group={id} controls={data().controls} t={t()} save={save} />
              }</Show>
              <Show when={group() === 'device'}>
                <power.Rows actions={['reboot', 'reset_calibration', 'shutdown']} />
                <StockDetails data={data()} t={t()} locale={props.locale} features={props.features} />
              </Show>
            </>
          }</Show>
        </ul>
        <Show when={(group() === 'device' || group() === 'software') && source.snapshot()}>
          <power.Status />
        </Show>
      </Show>
      <p class={quiet() ? 'cw-visually-hidden' : 'cw-supporting-text'} role="status">{feedback()}</p>
      <Toast message={toast.message()} />
    </section>
  );
}
