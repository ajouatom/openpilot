import { For, Show, createMemo, createSignal } from 'solid-js';
import { Button, Dialog, Spinner, Switch } from '@carrot/ui';
import type { Capabilities, RemoteDevice } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { bluetoothLabels } from './labels';
import { createBluetooth } from './session';
import { Editor } from './Editor';
import { Dongle } from './Dongle';
import { Pairing } from './Pairing';
import '../../pages/bluetooth/bluetooth.css';
import './styles.css';

export function BluetoothView(props: { locale: Locale; features: Capabilities }) {
  const bt = createBluetooth(() => props.features);
  const t = createMemo(() => bluetoothLabels(props.locale));
  const [editor, setEditor] = createSignal<RemoteDevice>();
  const [forget, setForget] = createSignal<RemoteDevice>();
  const [scanned, setScanned] = createSignal(false);
  const blocked = () => !bt.writable() || bt.busy() || !!bt.error() || !!bt.status()?.pairing;
  const disabled = () => blocked() || !!bt.status()?.learning;
  const paired = createMemo(() => bt.status()?.devices.filter(d => d.paired) ?? []);
  const nearby = createMemo(() => bt.status()?.devices.filter(d => !d.paired) ?? []);
  const scan = async () => {
    if (await bt.request({ action: 'scan' })) setScanned(true);
  };
  const radio = async (enabled: boolean) => {
    if (await bt.request({ action: 'radio', enabled })) setScanned(false);
  };
  const remove = async (address: string) => {
    if (await bt.request({ action: 'forget', address })) setForget(undefined);
  };
  const refresh = () => <Button size="sm" disabled={bt.busy()} onClick={bt.refresh}>{t().refresh}</Button>;
  return (
    <div class="bt-page bt-stack">
      <Show when={bt.supported()} fallback={<p role="status" data-bt="unsupported">{t().unsupported}</p>}>
        <Show when={bt.error()}>{key =>
          <div class="bt-actions"><span role="alert">{t()[key()]}</span>{refresh()}</div>
        }</Show>
        <Show when={!bt.status() && !bt.error()}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
        <Show when={bt.status()}>{status => <>
          <section class="bt-panel bt-stack" aria-label={t().bluetoothRadio}>
            <div class="bt-toolbar">
              <div class="bt-toggle">
                <span class="cw-section-title">{t().bluetoothRadio}</span>
                <Switch label={t().bluetoothRadio} checked={status().enabled} disabled={disabled()} onChange={radio} />
              </div>
              <div class="bt-actions">
                <span class="cw-supporting-text" role="status">
                  {!status().enabled ? t().bluetoothOff : status().available
                    ? t().bluetoothConnectedCount.replace('{count}', String(paired().filter(device => device.connected).length)) : ''}
                </span>
                <Show when={!bt.error()}>{refresh()}</Show>
              </div>
            </div>
            <Show when={!bt.writable()}><p class="cw-supporting-text">{t().readOnly}</p></Show>
            <Show when={!status().enabled}><p data-bt="off" class="cw-supporting-text">{t().bluetoothEnableHint}</p></Show>
            <Show when={status().enabled && !status().available}>
              <p role="status" data-bt="unavailable">{t().unavailable}</p>
            </Show>
            <Show when={status().failed}>{address =>
              <p role="alert">{paired().some(device => device.address === address()) ? t().connectFailed : t().failed} · {address()}</p>
            }</Show>
          </section>
          <Show when={status().enabled && status().available}>
            <div class="bt-layout">
              <section class="bt-stack bt-panel" aria-labelledby="bt-paired">
                <h2 class="cw-section-title" id="bt-paired">{t().bluetoothRegistered}</h2>
                <Show when={!paired().length}><p class="cw-supporting-text">{t().bluetoothEmpty}</p></Show>
                <For each={paired()} keyed={remote => remote.address}>{device => {
                  const address = device().address;
                  const name = () => device().name || address;
                  const connect = () => device().connected ? t().bluetoothDisconnect : t().bluetoothConnect;
                  return (
                    <article data-device={address} class="bt-device bt-stack">
                      <h3 class="cw-section-label">{name()}</h3>
                      <p class="cw-supporting-text">{[
                        device().connected ? t().bluetoothConnected : t().bluetoothDisconnected,
                        device().battery != null && t().bluetoothBattery.replace('{level}', String(device().battery)),
                        device().config && (device().config?.enabled ? t().bluetoothMappingOn : t().bluetoothMappingOff),
                      ].filter(Boolean).join(' · ')}</p>
                      <div class="bt-actions">
                        <Button size="sm" class={device().connected ? 'bt-disconnect' : 'bt-connect'} disabled={disabled()}
                          aria-label={connect() + ' · ' + name()}
                          onClick={() => void bt.request({ action: device().connected ? 'disconnect' : 'connect', address })}>
                          {connect()}
                        </Button>
                        <Button size="sm" class="bt-edit" aria-haspopup="dialog" aria-label={t().bluetoothDetails + ' · ' + name()}
                          disabled={blocked() || (!!status().learning && status().learning !== address)}
                          onClick={() => setEditor(device())}>{t().bluetoothDetails}</Button>
                        <Button size="sm" class="bt-forget" variant="weak" disabled={disabled()} aria-haspopup="dialog"
                          aria-label={t().bluetoothForget + ' · ' + name()} onClick={() => setForget(device())}>
                          {t().bluetoothForget}
                        </Button>
                      </div>
                    </article>
                  );
                }}</For>
              </section>
              <section class="bt-stack bt-panel" aria-labelledby="bt-nearby">
                <div class="bt-actions bt-scan">
                  <h2 class="cw-section-title" id="bt-nearby">{t().bluetoothDiscover}</h2>
                  <Button size="sm" variant="primary" disabled={disabled() || status().discovering} onClick={scan}>
                    {scanned() ? t().bluetoothScanAgain : t().bluetoothScan}
                  </Button>
                </div>
                <Show when={status().discovering}>
                  <div class="bt-actions cw-supporting-text" role="status"><Spinner size="sm" />{t().scanning}</div>
                </Show>
                <Show when={!status().discovering && !nearby().length}>
                  <p role="status" class="cw-supporting-text">{scanned() ? t().bluetoothNoResults : t().scanHint}</p>
                </Show>
                <For each={nearby()} keyed={remote => remote.address}>{device =>
                  <article class="bt-device bt-actions" data-device={device().address}>
                    <div>
                      <h3 class="cw-section-label">{device().name || device().address}</h3>
                      <Show when={device().name}><p class="cw-supporting-text">{device().address}</p></Show>
                    </div>
                    <Button size="sm" class="bt-pair" aria-haspopup="dialog" disabled={disabled()}
                      aria-label={t().bluetoothPair + ' · ' + (device().name || device().address)}
                      onClick={() => void bt.request({ action: 'pair', address: device().address })}>
                      {t().bluetoothPair}
                    </Button>
                  </article>
                }</For>
              </section>
            </div>
          </Show>
          <Show when={typeof status().obd_address === 'string'}>
            <Dongle locale={props.locale} bt={bt} t={t()} disabled={disabled()} />
          </Show>
          <Show keyed when={bt.writable() && status().pairing}>{address =>
            <Pairing address={address} bt={bt} t={t()} />
          }</Show>
          <Show keyed when={editor()}>{device =>
            <Editor device={device} bt={bt} t={t()} close={() => setEditor(undefined)} />
          }</Show>
          <Show keyed when={forget()}>{device => {
            const close = () => { if (!bt.busy()) setForget(undefined); };
            return (
              <Dialog open class="bt-confirm-forget" title={t().bluetoothForget} closeLabel={t().cancel} onClose={close}
                footer={<>
                  <Button size="sm" disabled={bt.busy()} onClick={close}>{t().cancel}</Button>
                  <Button size="sm" variant="danger" disabled={disabled()} onClick={() => void remove(device.address)}>
                    {t().bluetoothForget}
                  </Button>
                </>}>
                <p class="cw-section-label">{device.name || device.address}</p>
                <p>{t().forget}</p>
                <Show when={status().obd_address === device.address}><p>{t().forgetDongle}</p></Show>
                <Show when={bt.error()}>{key => <p role="alert">{t()[key()]}</p>}</Show>
              </Dialog>
            );
          }}</Show>
        </>}</Show>
      </Show>
    </div>
  );
}
