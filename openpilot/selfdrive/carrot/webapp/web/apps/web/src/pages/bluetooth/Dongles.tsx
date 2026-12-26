import { For, Show, createSignal } from 'solid-js';
import { Button, Dialog, SelectField } from '@carrot/ui';
import { ConfirmActionDialog } from '@/features/confirm-action';
import { bluetoothStatus, canConfigure, dongles, forgetDongle, samplePin, selectDongle, type DongleId } from '@/entities/bluetooth';
import { t } from '@/shared/i18n';

export function Dongles(props: { scanned: boolean }) {
  const [verify, setVerify] = createSignal(false);
  const [pin, setPin] = createSignal('');
  const [failed, setFailed] = createSignal(false);
  const [forget, setForget] = createSignal<DongleId | null>(null);
  const choose = (id: DongleId) => {
    if (id === 'serial' && !bluetoothStatus().serialPaired) {
      setPin('');
      setFailed(false);
      setVerify(true);
    } else selectDongle(id);
  };
  return (
    <section class="bt-panel bt-stack" aria-labelledby="bt-obd-title">
      <div class="bt-actions bt-scan">
        <h2 class="cw-section-title" id="bt-obd-title">{t('depthDongle')}</h2>
        <a class="cw-btn cw-btn--secondary cw-btn--sm" href="#/system/diagnostics/obd">{t('depthObdDiagnostics')}</a>
      </div>
      <p class="cw-supporting-text">{t('depthObdHint')}</p>
      <For each={dongles}>
        {(dongle) => {
          const current = () => bluetoothStatus().obdId === dongle.id;
          const paired = () => dongle.id === 'serial' && bluetoothStatus().serialPaired;
          const label = () => t(current() ? 'depthObdOff' : dongle.id === 'serial' && !paired() ? 'depthObdPin' : 'depthObdUse');
          return (
            <Show when={props.scanned || current() || paired()}>
              <div class="bt-device bt-actions bt-scan">
                <span class="cw-section-label">{dongle.name}</span>
                <Show when={current()}>
                  <span role="status" class="cw-supporting-text">{t(bluetoothStatus().enabled ? 'bluetoothConnected' : 'bluetoothDisconnected')}</span>
                </Show>
                <div class="bt-actions">
                  <Button size="sm" variant="secondary" disabled={!canConfigure()}
                    aria-label={`${label()} · ${dongle.name}`} onClick={() => current() ? selectDongle(null) : choose(dongle.id)}>
                    {label()}
                  </Button>
                  <Show when={current() || paired()}>
                    <Button size="sm" variant="weak" disabled={!canConfigure()} aria-haspopup="dialog"
                      aria-label={`${t('depthRemove')} · ${dongle.name}`} onClick={() => setForget(dongle.id)}>{t('depthRemove')}</Button>
                  </Show>
                </div>
              </div>
            </Show>
          );
        }}
      </For>
      <Dialog open={verify()} onClose={() => setVerify(false)} title={t('depthObdPin')} closeLabel={t('close')}
        footer={<>
          <Button size="sm" variant="secondary" onClick={() => setVerify(false)}>{t('cancel')}</Button>
          <Button size="sm" disabled={!canConfigure() || !pin()} onClick={() => {
            if (selectDongle('serial', pin())) setVerify(false);
            else setFailed(true);
          }}>{t('bluetoothPair')}</Button>
        </>}>
        <p class="cw-supporting-text">{t('depthPinHint', { pin: samplePin })}</p>
        <SelectField label="PIN" value={pin()} onChange={(value) => { setPin(value); setFailed(false); }}
          options={['', 'DEMO-B', samplePin].map(value => ({ label: value || '—', value }))} />
        <Show when={failed()}><p role="alert">{t('depthPinWrong')}</p></Show>
      </Dialog>
      <ConfirmActionDialog open={Boolean(forget())} title={t('depthRemove')} body={t('depthObdDelete')}
        confirmLabel={t('depthRemove')} cancelLabel={t('cancel')} onClose={() => setForget(null)}
        onConfirm={() => { const id = forget(); if (id) forgetDongle(id); setForget(null); }} />
    </section>
  );
}
