import { For, Show, createEffect, createMemo, createSignal } from 'solid-js';
import { Button, Spinner, Switch } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
import type { Capabilities, RemoteDevice, SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../ConfirmDialog';
import type { SaveSetting } from '../settings/edits';
import { bluetoothLabels } from './labels';
import { createBluetooth } from './session';
import { Editor } from './Editor';
import { CarMode } from './CarMode';
import { Dongle, looksLikeDongle } from './Dongle';
import { Pairing } from './Pairing';
import '../../pages/bluetooth/bluetooth.css';
import './styles.css';

export function BluetoothView(props: {
  locale: Locale; features: Capabilities; car: boolean; snapshot?: SettingsSnapshot; save: SaveSetting; onStatus: (text?: string) => void;
}) {
  const bt = createBluetooth(() => props.features);
  const t = createMemo(() => bluetoothLabels(props.locale));
  const [editor, setEditor] = createSignal<RemoteDevice>();
  const [forget, setForget] = createSignal<Pick<RemoteDevice, 'address' | 'name' | 'b1'>>();
  const [asked, setAsked] = createSignal(false);
  const [starting, setStarting] = createSignal(false);
  const scan = () => !asked() ? 'idle' : starting() || bt.status()?.discovering ? 'searching' : 'complete';
  const [afterPair, setAfterPair] = createSignal(false);
  // One request runs at a time. A tap during another request is ignored, so its button keeps the focus.
  const ready = () => !!bt.status()?.enabled && !!bt.status()?.available;
  const blocked = () => !bt.writable() || !!bt.error();
  const locked = () => blocked() || !!bt.status()?.learning;
  const disabled = () => locked() || !ready();
  const b1 = () => bt.status()?.b1;
  const current = () => b1()?.address || b1()?.selected;
  // The selected dongle has its own panel and is never offered as a remote.
  const dongle = () => bt.status()?.obd_address;
  const paired = createMemo(() => bt.status()?.devices.filter(d =>
    d.paired && !d.b1 && d.address !== current() && d.address !== dongle()) ?? []);
  const nearby = createMemo(() => bt.status()?.devices.filter(d =>
    d.address !== current() && d.address !== dongle() && (d.b1 ? !!b1() : !d.paired && !looksLikeDongle(d.name))) ?? []);
  const alike = (device: RemoteDevice) => nearby().some(other => other !== device && other.name === device.name);
  // The adapter ends its own scan. Cancel only stops waiting for it here.
  const search = async () => {
    if (scan() === 'searching') return setAsked(false);
    if (bt.busy()) return;
    setAsked(true);
    setStarting(true);
    if (!await bt.request({ action: 'scan' })) setAsked(false);
    setStarting(false);
  };
  const radio = (enabled: boolean) => {
    setAsked(false);
    void bt.request({ action: 'radio', enabled });
  };
  const pair = (address: string) => {
    setAfterPair(false);
    void bt.request({ action: 'pair', address });
  };
  const remove = () => {
    const target = forget();
    setForget(undefined);
    if (!target || locked() || (target.b1 && target.address !== current())) return;
    void bt.request({ action: target.b1 ? 'b1_forget' : 'forget', address: target.address });
  };
  const removal = () => {
    const target = forget();
    if (!target) return '';
    if (target.b1) return t().b1Confirm.replace('{device}', target.name);
    const body = t().forget.replace('{device}', target.name || target.address);
    return dongle() === target.address ? body + ' ' + t().forgetDongle : body;
  };
  const summary = () => {
    const status = b1();
    if (bt.error() || !status || !Object.hasOwn(t().b1State, status.state)) return t().error;
    const statusLabels = t().b1State;
    const state = statusLabels[status.state as keyof typeof statusLabels];
    const firmware = t().b1Firmware;
    const { left, right } = status.lamps ?? {};
    return [
      state, left && right ? t().lampBoth : left ? t().lampLeft : right && t().lampRight,
      status.address && Object.hasOwn(firmware, status.firmware) && firmware[status.firmware as keyof typeof firmware],
    ].filter(Boolean).join(' · ');
  };
  const monitor = () => <Show when={current()}>{address =>
    <article class="bt-device bt-stack" data-bt="b1">
      <h3 class="cw-section-label">{t().b1}</h3>
      <p class="cw-supporting-text" role="status">{t().b1Auto} · {summary()}</p>
      <div class="bt-actions">
        <Button size="sm" variant="secondary" aria-haspopup="dialog" disabled={disabled() || b1()?.state === 'updating'}
          onClick={() => setForget({ b1: true, name: t().b1, address: address() })}>{t().b1Forget}</Button>
      </div>
    </article>
  }</Show>;
  createEffect(() => {
    const status = bt.status();
    if (!status) return undefined;
    if (!status.enabled) return t().bluetoothOff;
    if (!status.available) return undefined;
    const count = paired().filter(device => device.connected).length;
    return count ? t().bluetoothConnectedCount.replace('{count}', String(count)) : t().bluetoothDisconnected;
  }, text => {
    props.onStatus(text);
    return () => props.onStatus(undefined);
  });
  let pairing: string | undefined;
  createEffect(() => ({ status: bt.status(), open: afterPair() }), ({ status, open }) => {
    const finished = pairing;
    if (!status) return;
    pairing = status.pairing ?? undefined;
    if (!finished || pairing) return;
    setAfterPair(false);
    const device = open && status.failed !== finished && status.devices.find(d => d.address === finished && d.paired);
    if (device) setEditor(device);
  });
  return (
    <div class="bt-page bt-stack">
      <Show when={bt.supported()} fallback={<p role="status" data-bt="unsupported">{t().unsupported}</p>}>
        <Show when={bt.error()}>{key =>
          <div class="bt-actions">
            <span role="alert">{t()[key()]}</span>
            <Button size="sm" variant="secondary" onClick={bt.refresh}>{t().refresh}</Button>
          </div>
        }</Show>
        <Show when={!bt.status() && !bt.error()}><LoadingRows label={t().loading} /></Show>
        <Show when={bt.status()}>{status => <>
          <section class="bt-panel bt-stack" aria-label={t().bluetoothRadio}>
            <div class="bt-toggle">
              <span class="cw-section-title">{t().bluetoothRadio}</span>
              <Switch label={t().bluetoothRadio} checked={status().enabled} disabled={locked()} onChange={radio} />
            </div>
            <Show when={!bt.writable()}><p class="cw-supporting-text">{t().readOnly}</p></Show>
            <Show when={!status().enabled}><p role="status" data-bt="off" class="cw-supporting-text">{t().bluetoothEnableHint}</p></Show>
            <Show when={status().enabled && !status().available}>
              <p role="status" class="cw-supporting-text" data-bt="unavailable">{t().unavailable}</p>
            </Show>
            <Show when={status().failed}>{address =>
              <p role="alert">{paired().some(device => device.address === address()) ? t().connectFailed : t().failed} · {
                status().devices.find(device => device.address === address())?.name || address()}</p>
            }</Show>
          </section>
          <Show when={!props.car} fallback={<CarMode t={t()} bt={bt} disabled={disabled()} />}>
            <div class="bt-layout">
              <section class="bt-stack bt-panel" aria-labelledby="bt-paired">
                <h2 class="cw-section-title" id="bt-paired">{t().bluetoothRegistered}</h2>
                <Show when={!paired().length && !current()}>
                  <p class="cw-supporting-text">{ready() ? t().bluetoothEmpty : t().pairedOff}</p>
                </Show>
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
                        device().config?.enabled ? t().bluetoothMappingOn : t().bluetoothMappingOff,
                      ].filter(Boolean).join(' · ')}</p>
                      <div class="bt-actions">
                        <Button size="sm" variant="secondary" class={device().connected ? 'bt-disconnect' : 'bt-connect'} disabled={disabled()}
                          aria-label={connect() + ' · ' + name()}
                          onClick={() => void bt.request({ action: device().connected ? 'disconnect' : 'connect', address })}>
                          {connect()}
                        </Button>
                        <Button size="sm" variant="secondary" class="bt-edit" aria-haspopup="dialog" aria-label={t().bluetoothDetails + ' · ' + name()}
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
                {monitor()}
              </section>
              <section class="bt-stack bt-panel" aria-labelledby="bt-nearby">
                <div class="bt-actions bt-scan">
                  <h2 class="cw-section-title" id="bt-nearby">{t().bluetoothDiscover}</h2>
                  <Button size="sm" variant="primary" disabled={disabled()} onClick={() => void search()}>
                    {scan() === 'searching' ? t().cancel : scan() === 'complete' ? t().bluetoothScanAgain : t().bluetoothScan}
                  </Button>
                </div>
                <Show when={scan() === 'idle'}><p class="cw-supporting-text">{t().scanHint}</p></Show>
                <Show when={scan() === 'searching'}>
                  <div class="bt-actions cw-supporting-text" role="status"><Spinner size="sm" />{t().scanning}</div>
                </Show>
                <Show when={scan() === 'complete'}>
                  <Show when={!nearby().length}><p role="status" class="cw-supporting-text">{t().bluetoothNoResults}</p></Show>
                  <Show when={!current() && ['multiple', 'claimed'].includes(b1()?.state ?? '')}>
                    <p role="status" class="cw-supporting-text">{t().b1} · {summary()}</p>
                  </Show>
                  <For each={nearby()} keyed={remote => remote.address}>{device =>
                    <div class="bt-device bt-actions" data-device={device().address}>
                      <h3 class="cw-section-label">
                        {device().name ? alike(device()) ? device().name + ' · ' + device().address : device().name : device().address}
                      </h3>
                      <Show when={device().b1} fallback={
                        <Button size="sm" variant="secondary" class="bt-pair" aria-haspopup="dialog" disabled={disabled()}
                          aria-label={t().bluetoothPair + ' · ' + (device().name || device().address)}
                          onClick={() => pair(device().address)}>
                          {t().bluetoothPair}
                        </Button>
                      }>
                        <Show when={!current()} fallback={<p class="cw-supporting-text">{t().b1Replace}</p>}>
                          <Button size="sm" variant="secondary" class="bt-b1-select" disabled={disabled() || b1()?.state === 'updating'}
                            onClick={() => void bt.request({ action: 'b1_register', address: device().address })}>
                            {t().b1Select}
                          </Button>
                        </Show>
                      </Show>
                    </div>
                  }</For>
                </Show>
              </section>
            </div>
            <Show when={typeof status().obd_address === 'string'}>
              <Dongle locale={props.locale} bt={bt} t={t()} disabled={disabled()} scanned={scan() === 'complete'} pair={pair}
                snapshot={props.snapshot} save={props.save} />
            </Show>
            <section class="bt-stack bt-panel" aria-labelledby="bt-car-link">
              <div class="bt-actions bt-scan">
                <h2 class="cw-section-title" id="bt-car-link">{t().carTag}</h2>
                <a class="cw-btn cw-btn--secondary cw-btn--sm" href="/system/diagnostics/bluetooth?mode=car">{t().carTitle}</a>
              </div>
              <p class="cw-supporting-text">{t().carAbout}</p>
            </section>
          </Show>
          <Show keyed when={bt.writable() && status().pairing}>{address =>
            <Pairing address={address} bt={bt} t={t()} openSettings={afterPair()} setOpenSettings={setAfterPair} />
          }</Show>
          <Show keyed when={editor()}>{device =>
            <Editor device={device} bt={bt} t={t()} close={() => setEditor(undefined)} />
          }</Show>
          <ConfirmDialog class="bt-confirm-forget" open={!!forget()} title={forget()?.b1 ? t().b1Forget : t().bluetoothForget} body={removal()}
            confirmLabel={forget()?.b1 ? t().b1Forget : t().bluetoothForget} cancelLabel={t().cancel} closeLabel={t().close}
            disabled={locked() || (!!forget()?.b1 && forget()?.address !== current())}
            onConfirm={remove} onClose={() => setForget(undefined)} />
        </>}</Show>
      </Show>
    </div>
  );
}
