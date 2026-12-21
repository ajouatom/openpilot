import { DetailHeader } from '@/shared/ui/detail-header';
import { For, Show, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, SelectField, Spinner, Switch } from '@carrot/ui';
import { ConfirmActionDialog } from '@/features/confirm-action';
import {
  b1Name, bluetoothStatus, canConfigure, changeDevice, deviceState, remotes, runtime,
  setAutoConnect, setRuntime, temporary, toggleRadio, type Remote,
} from '@/entities/bluetooth';
import { t } from '@/shared/i18n';
import { Dongles } from './Dongles';
import { RemoteEditor } from './RemoteEditor';
import './bluetooth.css';

const runtimeKeys = {
  ready: 'bluetoothReady', moving: 'bluetoothMoving', cruise: 'bluetoothCruise', stale: 'bluetoothStale',
} as const;

export function BluetoothPage() {
  const [scan, setScan] = createSignal<'idle' | 'searching' | 'complete'>('idle');
  const [afterPair, setAfterPair] = createSignal(false);
  const [openSettings, setOpenSettings] = createSignal<string | null>(null);
  const [pair, setPair] = createSignal<Remote | null>(null);
  const [forget, setForget] = createSignal<Remote | 'b1' | null>(null);
  let timer: number | undefined;
  const resetScan = () => {
    window.clearTimeout(timer);
    setScan('idle');
  };
  onCleanup(() => window.clearTimeout(timer));
  const startScan = () => {
    if (!canConfigure()) return;
    setScan('searching');
    timer = window.setTimeout(() => setScan(canConfigure() ? 'complete' : 'idle'), 600);
  };
  const confirmPair = () => {
    const remote = pair();
    if (remote && changeDevice(remote, 'pair') && afterPair()) setOpenSettings(remote.id);
    setPair(null);
  };
  const confirmForget = () => {
    const item = forget();
    if (item === 'b1') setAutoConnect(false);
    else if (item) changeDevice(item, 'forget');
    setForget(null);
  };
  const forgetBody = () => {
    const item = forget();
    if (!item) return '';
    return item === 'b1' ? t('bluetoothB1Forget', { device: b1Name }) : t('bluetoothForgetBody', { device: item.name });
  };
  const status = () => !bluetoothStatus().enabled ? t('bluetoothOff') :
    bluetoothStatus().connectedCount ? t('bluetoothConnectedCount', { count: bluetoothStatus().connectedCount }) :
      t('bluetoothDisconnected');

  return (
    <div class="cw-page bt-page">
      <DetailHeader back="#/system/diagnostics" backLabel={t('destinationBack')} title={t('bluetoothTitle')}>
        <span class="cw-supporting-text detail-header__meta" role="status">{status()}</span>
      </DetailHeader>
      <p class="cw-supporting-text">{t('bluetoothMock')}</p>
      <section class="bt-panel bt-stack" aria-label={t('bluetoothRadio')}>
        <div class="bt-toolbar">
          <div class="bt-toggle">
            <span class="cw-section-title">{t('bluetoothRadio')}</span>
            <Switch label={t('bluetoothRadio')} checked={bluetoothStatus().enabled}
              disabled={!bluetoothStatus().setupAllowed}
              onChange={(next) => { resetScan(); toggleRadio(next); }} />
          </div>
          <div class="bt-field">
            <span class="cw-section-label">{t('bluetoothRuntime')}</span>
            <SelectField label={t('bluetoothRuntime')} value={runtime()}
              options={Object.entries(runtimeKeys).map(([value, key]) => ({ value, label: t(key) }))}
              onChange={(value) => {
                resetScan();
                setRuntime(value as keyof typeof runtimeKeys);
              }} />
          </div>
        </div>
        <Show when={!canConfigure()}>
          <p role="status" class="cw-supporting-text">
            {t(bluetoothStatus().setupAllowed ? 'bluetoothEnableHint' : 'bluetoothBlocked')}
          </p>
        </Show>
        <Show when={temporary()}><p role="alert">{t('bluetoothTemporary')}</p></Show>
      </section>
      <div class="bt-layout">
        <section class="bt-stack bt-panel" aria-labelledby="bt-paired">
          <h2 class="cw-section-title" id="bt-paired">{t('bluetoothRegistered')}</h2>
          <Show when={!bluetoothStatus().pairedCount && !bluetoothStatus().b1Registered}>
            <p class="cw-supporting-text">{t('bluetoothEmpty')}</p>
          </Show>
          <For each={remotes}>
            {(remote) => {
              const paired = () => deviceState(remote.id);
              const linked = () => paired()?.connected;
              const label = () => t(linked() ? 'bluetoothDisconnect' : 'bluetoothConnect');
              return (
                <Show when={Boolean(paired())}>
                  <article class="bt-device bt-stack">
                    <h3 class="cw-section-label">{remote.name}</h3>
                    <p class="cw-supporting-text">
                      {t(linked() ? 'bluetoothConnected' : 'bluetoothDisconnected')}
                      {' · '}{t('bluetoothBattery', { level: remote.battery })}
                      {' · '}{t(paired()?.profile.enabled ? 'bluetoothMappingOn' : 'bluetoothMappingOff')}
                    </p>
                    <div class="bt-actions">
                      <Button variant="secondary" size="sm" disabled={!canConfigure()}
                        aria-label={`${label()} · ${remote.name}`}
                        onClick={() => changeDevice(remote, linked() ? 'disconnect' : 'connect')}>{label()}</Button>
                      <RemoteEditor remote={remote} launch={openSettings() === remote.id} onLaunched={() => setOpenSettings(null)} />
                      <Button variant="weak" size="sm" aria-haspopup="dialog" disabled={!canConfigure()}
                        aria-label={`${t('bluetoothForget')} · ${remote.name}`}
                        onClick={() => setForget(remote)}>{t('bluetoothForget')}</Button>
                    </div>
                  </article>
                </Show>
              );
            }}
          </For>
          <Show when={bluetoothStatus().b1Registered}>
            <article class="bt-device bt-stack">
              <h3 class="cw-section-label">{b1Name}</h3>
              <p class="cw-supporting-text" role="status">
                {t('bluetoothB1')} · {t(bluetoothStatus().enabled ? 'bluetoothConnected' : 'bluetoothDisconnected')}
              </p>
              <div class="bt-actions">
                <Button variant="secondary" size="sm" disabled={!canConfigure()} aria-haspopup="dialog"
                  onClick={() => setForget('b1')}>{t('bluetoothB1Off')}</Button>
              </div>
            </article>
          </Show>
        </section>
        <section class="bt-stack bt-panel" aria-labelledby="bt-nearby">
          <div class="bt-actions bt-scan">
            <h2 class="cw-section-title" id="bt-nearby">{t('bluetoothDiscover')}</h2>
            <Button variant="primary" size="sm" disabled={!canConfigure()}
              onClick={() => scan() === 'searching' ? resetScan() : startScan()}>
              {t(scan() === 'searching' ? 'cancel' : scan() === 'complete' ? 'bluetoothScanAgain' : 'bluetoothScan')}
            </Button>
          </div>
          <Show when={scan() === 'idle'}><p class="cw-supporting-text">{t('bluetoothScanHint')}</p></Show>
          <Show when={scan() === 'searching'}>
            <div class="bt-actions cw-supporting-text" role="status"><Spinner size="sm" />{t('bluetoothScanning')}</div>
          </Show>
          <Show when={scan() === 'complete'}>
            <Show when={bluetoothStatus().pairedCount === remotes.length && bluetoothStatus().b1Registered && bluetoothStatus().serialPaired && bluetoothStatus().obdId === 'ble'}>
              <p role="status" class="cw-supporting-text">{t('bluetoothNoResults')}</p>
            </Show>
            <For each={remotes}>
              {(remote) => (
                <Show when={!deviceState(remote.id)}>
                  <div class="bt-device bt-actions">
                    <h3 class="cw-section-label">{remote.name}</h3>
                    <Button variant="secondary" size="sm" aria-haspopup="dialog" disabled={!canConfigure()}
                      aria-label={`${t('bluetoothPair')} · ${remote.name}`}
                      onClick={() => { setAfterPair(false); setPair(remote); }}>{t('bluetoothPair')}</Button>
                  </div>
                </Show>
              )}
            </For>
            <Show when={!bluetoothStatus().b1Registered}>
              <div class="bt-device bt-actions">
                <h3 class="cw-section-label">{b1Name}</h3>
                <Button size="sm" variant="secondary" disabled={!canConfigure()}
                  onClick={() => setAutoConnect(true)}>{t('bluetoothB1On')}</Button>
              </div>
            </Show>
          </Show>
        </section>
      </div>
      <Dongles scanned={scan() === 'complete'} />
      <Dialog open={Boolean(pair())} title={t('bluetoothPair')} closeLabel={t('close')}
        onClose={() => setPair(null)}
        footer={<>
          <Button size="sm" variant="secondary" onClick={() => setPair(null)}>{t('cancel')}</Button>
          <Button size="sm" variant="primary" disabled={!canConfigure()} onClick={confirmPair}>{t('bluetoothPair')}</Button>
        </>}>
        <div class="bt-stack">
          <p class="cw-supporting-text">{t('bluetoothPairPrompt', { device: pair()?.name ?? '' })}</p>
          <strong class="cw-section-title">{pair()?.code}</strong>
          <div class="bt-toggle">
            <span>{t('obdPairEdit')}</span>
            <Switch label={t('obdPairEdit')} checked={afterPair()} onChange={setAfterPair} />
          </div>
        </div>
      </Dialog>
      <ConfirmActionDialog open={Boolean(forget())} title={t(forget() === 'b1' ? 'bluetoothB1Off' : 'bluetoothForget')}
        body={forgetBody()} confirmLabel={t(forget() === 'b1' ? 'bluetoothB1Off' : 'bluetoothForget')}
        cancelLabel={t('cancel')} onConfirm={confirmForget} onClose={() => setForget(null)} />
    </div>
  );
}
