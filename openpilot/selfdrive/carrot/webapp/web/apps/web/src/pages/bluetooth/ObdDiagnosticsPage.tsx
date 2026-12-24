import { DetailHeader } from '@/shared/ui/detail-header';
import { For, Show, createSignal, onCleanup } from 'solid-js';
import { Button, SelectField } from '@carrot/ui';
import { bluetoothStatus, ecuSamples, modules, moduleSample, standardSample } from '@/entities/bluetooth';
import { t } from '@/shared/i18n';
import './bluetooth.css';

const views = {
  live: 'obdLive', cells: 'obdCells', ecu: 'obdEcu', standard: 'obdStandards',
  faults: 'obdFaults', modules: 'obdModules', link: 'obdLink',
} as const;

function Values(props: { rows: string[][] }) {
  return (
    <dl class="obd-values">
      <For each={props.rows}>{(pair) => (
        <div><dt class="cw-supporting-text">{pair[0]}</dt><dd class="cw-section-label">{pair[1]}</dd></div>
      )}</For>
    </dl>
  );
}

export function ObdDiagnosticsPage() {
  const [view, setView] = createSignal('live');
  const [ev, setEv] = createSignal(true);
  const [moduleId, setModule] = createSignal(0);
  const [ecuId, setEcu] = createSignal(0);
  const [paused, setPaused] = createSignal(false);
  const [frame, setFrame] = createSignal(0);
  const [read, setRead] = createSignal<'idle' | 'reading' | 'done'>('idle');
  const active = () => bluetoothStatus().enabled && Boolean(bluetoothStatus().obdDevice);
  const interval = window.setInterval(() => {
    if (active() && !paused() && view() === 'live' && !document.hidden) setFrame((n) => (n + 1) % 5);
  }, 2000);
  let timeout: number | undefined;
  const clear = () => {
    window.clearTimeout(timeout);
    setRead('idle');
  };
  onCleanup(() => {
    window.clearInterval(interval);
    window.clearTimeout(timeout);
  });
  const request = () => {
    if (read() !== 'idle') return clear();
    setRead('reading');
    timeout = window.setTimeout(() => setRead('done'), 800);
  };
  const cellModule = () => modules[moduleId()];
  const live = () => ev() ? [
    [t('obdCharge'), '76.5%'], [t('obdVoltage'), (752 + frame() / 10).toFixed(1) + ' V'],
    [t('obdCurrent'), (1.1 + frame() / 10).toFixed(1) + ' A'], [t('obdTemp'), '24 °C'], [t('obdSpeed'), '0 km/h'],
  ] : [['RPM', String(780 + frame())], [t('obdTemp'), '83 °C'], [t('obdSpeed'), '0 km/h'], [t('obdVoltage'), '13.8 V']];
  return (
    <div class="cw-page bt-page">
      <DetailHeader back="#/system/diagnostics" backLabel={t('destinationBack')} title={t('depthObdDiagnostics')} />
      <p class="cw-supporting-text">{t('obdSampleOnly')}</p>
      <section class="bt-panel bt-stack">
        <div class="bt-actions bt-scan">
          <h2 class="cw-section-title">{bluetoothStatus().obdDevice ?? t('depthDongle')}</h2>
          <a class="cw-btn cw-btn--secondary cw-btn--sm" href="#/system/diagnostics/bluetooth">{t('obdDongleOpen')}</a>
        </div>
        <Show when={!active()}><p role="status">{t(bluetoothStatus().enabled ? 'obdNoDongle' : 'bluetoothEnableHint')}</p></Show>
        <div class="bt-toolbar">
          <div class="bt-field">
            <span class="cw-section-label">{t('obdView')}</span>
            <SelectField value={view()} label={t('obdView')} onChange={(id) => { clear(); setView(id); }}
              options={Object.entries(views).map(([value, key]) => ({ value, label: t(key) }))} />
          </div>
          <div class="bt-field">
            <span class="cw-section-label">{t('obdProfile')}</span>
            <SelectField value={ev() ? 'ev' : 'ice'} label={t('obdProfile')}
              onChange={(value) => { clear(); setEv(value === 'ev'); setEcu(value === 'ev' ? 0 : 1); }}
              options={[{ value: 'ev', label: t('obdBattery') }, { value: 'ice', label: t('obdFuel') }]} />
          </div>
        </div>
        <Show when={view() === 'link'}>
          <Values rows={[[t('bluetoothRadio'), t(bluetoothStatus().enabled ? 'bluetoothConnected' : 'bluetoothOff')],
            [t('depthDongle'), t(active() ? 'bluetoothConnected' : 'bluetoothDisconnected')]]} />
          <p class="cw-supporting-text">{t('depthObdHint')}</p>
        </Show>
        <Show when={active()}>
          <Show when={view() === 'live'}>
            <Values rows={live()} />
            <Button size="sm" onClick={() => setPaused(!paused())}>{t(paused() ? 'obdResume' : 'obdPause')}</Button>
          </Show>
          <Show when={view() === 'cells'}>
            <Show when={ev()} fallback={<p>{t('obdNoCells')}</p>}>
              <SelectField value={String(moduleId())} label={t('obdModule')} onChange={(id) => setModule(Number(id))}
                options={modules.map((item, i) => ({ value: String(i), label: item.name }))} />
              <Values rows={[
                [t('obdSpread'), (Math.max(...cellModule().cells) - Math.min(...cellModule().cells)) + ' mV'],
                [t('obdHealth'), cellModule().health.toFixed(1) + '%'], [t('obdTemp'), cellModule().temperature + ' °C'],
                ...cellModule().cells.map((v, i) => [`${t('obdCells')} ${moduleId() * cellModule().cells.length + i + 1}`, (v / 1000).toFixed(3) + ' V']),
              ]} />
            </Show>
          </Show>
          <Show when={view() === 'ecu'}>
            <SelectField value={String(ecuId())} label="ECU" onChange={(id) => setEcu(Number(id))}
              options={ecuSamples.map((item, i) => ({ value: String(i), label: item.name }))} />
            <Values rows={ecuSamples[ecuId()].values} />
          </Show>
          <Show when={['standard', 'faults', 'modules'].includes(view())}>
            <Button size="sm" onClick={request}>{t(read() === 'reading' ? 'cancel' : read() === 'done' ? 'obdClearRead' : 'obdRead')}</Button>
            <Show when={read() === 'reading'}><p role="status">{t('obdRunning')}</p></Show>
            <Show when={read() === 'done'}>
              <Values rows={view() === 'standard' ? standardSample : view() === 'modules' ? moduleSample :
                [[ecuSamples[ecuId()].name, t('obdNoFault')]]} />
            </Show>
          </Show>
        </Show>
      </section>
    </div>
  );
}
