import { createMemo, For, Show } from 'solid-js';
import type { Capabilities, StockNetwork } from '@carrot/protocol';
import { Button, IconChevronRight, Spinner, SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { deviceGroups } from '@/shared/lib/stock-copy';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import { labels as menus, sshKeysHref } from '../menus';
import { labels, type Labels } from './labels';
import { createStockSource } from './source';
import { StockControls } from './StockControls';
import { StockCalibrationReset } from '../power';
import { StockDetails } from './StockDetails';
import './stock.css';

const identity = ['DeviceType', 'DongleId', 'HardwareSerial'] as const;
const software = ['Version', 'GitBranch', 'GitCommit', 'UpdaterCurrentDescription', 'UpdaterState',
  'UpdaterTargetBranch', 'LastUpdateTime'] as const;
type InfoKey = (typeof identity)[number] | (typeof software)[number];

function Info(props: { keys: readonly InfoKey[]; data: Record<string, string>; t: Labels }) {
  const display = (key: InfoKey) => {
    const value = props.data[key];
    if (key === 'UpdaterState') {
      switch (value) {
        case 'idle': case 'checking': case 'downloading': case 'finalizing': return props.t[value];
      }
    }
    return value || props.t.unavailable;
  };
  return (
    <For each={props.keys}>{key =>
      <Row label={key === 'Version' ? props.t.dvVersion : props.t[key]}>
        <span class="system-row__side">{display(key)}</span>
      </Row>
    }</For>
  );
}

function Network(props: { data: StockNetwork; t: Labels }) {
  return (
    <>
      <Row label={props.t.ip}><span class="system-row__side">{props.data.ipv4 || props.t.unavailable}</span></Row>
      <For each={props.data.networks} fallback={<li class="system-row cw-supporting-text">{props.t.noNetworks}</li>}>
        {wifi =>
          <Row label={wifi.ssid || props.t.dvHidden}
            help={wifi.security && wifi.security !== '--' ? wifi.security : props.t.dvOpen}>
            <span class="system-row__side">
              {wifi.connected ? props.t.dvConnected : props.t.dvDisconnected}
              <Show when={wifi.signal != null}> · {wifi.signal}%</Show>
            </span>
          </Row>
        }
      </For>
    </>
  );
}

export function StockView(props: {
  href: string; locale: Locale; features: Capabilities | undefined; navigate: (href: string, replace?: boolean) => void;
}) {
  const t = () => labels[props.locale];
  const group = createMemo(() => {
    const id = new URL(props.href, location.origin).searchParams.get('group');
    return deviceGroups.find(group => group.id === id)?.id ?? 'device';
  });
  const source = createStockSource(() => props.features, group);
  const editableGroup = () => {
    const id = group();
    return id === 'network' || id === 'software' ? undefined : id;
  };
  const feedback = () => {
    const result = source.result();
    return source.busy() ? t().saving : result ? t()[result] : '';
  };
  return (
    <section class="stock-panel" aria-label={t().dvGroup}>
      <SelectField label={t().dvGroup} value={group()} disabled={source.busy()}
        options={deviceGroups.map(({ id, title }) => ({ value: id, label: t()[title] }))}
        onChange={id => props.navigate('/system/device?group=' + id, true)} />
      <Show when={source.status() === 'loading'}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
      <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().error}</p>
          <Button size="sm" variant="secondary" onClick={() => source.retry()}>{t().retry}</Button>
        </div>
      </Show>
      <Show when={source.status() === 'ready'}>
        <Show when={!editableGroup()}><p class="cw-supporting-text">{t().dvReadOnly}</p></Show>
        <ul class="system-list preference-list">
          <Show when={group() === 'network' && source.network()}>{network =>
            <Network data={network()} t={t()} />
          }</Show>
          <Show when={source.snapshot()}>{data =>
            <>
              <Show when={group() === 'device'}><Info keys={identity} data={data().identity} t={t()} /></Show>
              <Show when={group() === 'software'}><Info keys={software} data={data().software} t={t()} /></Show>
              <Show when={group() === 'developer'}>
                <li>
                  <a class="system-row system-row--link" href={sshKeysHref}>
                    <span class="system-row__copy">
                      <strong class="system-row__title">{menus[props.locale].sshKeys}</strong>
                    </span>
                    <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
                  </a>
                </li>
              </Show>
              <Show keyed when={editableGroup()}>{id =>
                <StockControls group={id} controls={data().controls} t={t()} busy={source.busy()} save={source.save} />
              }</Show>
              <Show when={group() === 'device'}><StockDetails data={data()} t={t()} /></Show>
            </>
          }</Show>
        </ul>
        <Show when={group() === 'device' && source.snapshot()}>
          <StockCalibrationReset locale={props.locale} features={props.features} disabled={source.busy()} />
        </Show>
      </Show>
      <p class={feedback() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
    </section>
  );
}
