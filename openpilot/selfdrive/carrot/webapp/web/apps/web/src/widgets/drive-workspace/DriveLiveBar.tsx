import { createSignal, Show } from 'solid-js';
import { Button, Dialog, IconButton, IconClose, IconDisplay, IconInfo, IconPause, IconPlay, IconReset, NumberField, SelectField, Switch } from '@carrot/ui';
import { bluetoothStatus } from '@/entities/bluetooth';
import { DRIVE_CONTENT_LABELS } from '@/features/configure-drive-layout';
import { externalNavigation, setExternalNavigation } from '@/entities/destinations';
import {
  demoPaused, demoSeconds, demoVideoFailed, disconnectDemo, driveSnapshot, mapReason, mapReasons,
  setDemoPaused, setMapReason, startVision, visionPhase, type MapReason,
} from '@/entities/drive-state';
import type { DriveTelemetry } from '@/entities/drive-state';
import { cycleDisplayMode, preferences, setPreference, setHudVisible, webSettings, type DriveContentId } from '@/entities/web-settings';
import { t, type MessageKey } from '@/shared/i18n';

export const mapMessages: Record<MapReason, MessageKey> = {
  ready: 'driveNaviReady', position: 'livePosition', tiles: 'liveTiles', instruction: 'liveInstruction',
  route_position: 'liveOffRoute', route_match: 'liveMapMatch', route_recalculating: 'liveReroute',
  slow: 'liveSlow', unavailable: 'liveDisconnected',
};

/** Sample readings of a connected dongle. */
function demoObdPayload(telemetry: DriveTelemetry | null | undefined, connected: boolean) {
  if (!connected || !telemetry?.signals) return null;
  const obdData = {
    tires: [
      { pressurePsi: 35.4, temperatureC: 27 }, { pressurePsi: 35.1, temperatureC: 26 },
      { pressurePsi: 34.2, temperatureC: 26 }, { pressurePsi: 33.8, temperatureC: 25 },
    ],
    packVoltage: 376, packPower: Math.round(11 + telemetry.signals.aEgo * 28), battTempMax: 28,
    availDischargePower: 126, availChargePower: 58,
  };
  const [fl, fr, rl, rr] = obdData.tires.map((tire) => tire.pressurePsi);
  return {
    obd: true, fl, fr, rl, rr, temp: obdData.tires.map((tire) => tire.temperatureC),
    batt: obdData.battTempMax, volt: obdData.packVoltage, power: obdData.packPower,
    limitOut: obdData.availDischargePower, limitIn: obdData.availChargePower,
  };
}

export type DemoView = DriveContentId | 'layout';
const viewLabels: Record<DemoView, MessageKey> = {
  layout: 'driveLayout', ...DRIVE_CONTENT_LABELS,
};

export function DriveLiveBar(props: {
  view: DemoView;
  onView: (view: DemoView) => void;
  onStop: () => void;
}) {
  const [open, setOpen] = createSignal(false);
  const phase = () => visionPhase();
  const live = () => phase() === 'live';
  const pause = () => t(demoPaused() ? 'liveResume' : 'livePause');
  const mode = () => webSettings().displayMode;
  const display = () => t('driveDisplayAria', {
    mode: t(mode() === 'fit' ? 'driveDisplayFit' : mode() === 'crop' ? 'driveDisplayCrop' : 'driveDisplayNormal'),
  });
  const signals = () => driveSnapshot()?.telemetry?.signals;
  const obd = () => bluetoothStatus().enabled && bluetoothStatus().obdDevice;
  const battery = () => demoObdPayload(driveSnapshot()?.telemetry, !!obd());
  const pressure = () => battery() ?? signals()?.tpms;
  const options = () => Object.entries(viewLabels).map(([value, key]) => ({ value, label: t(key) }));
  const connection = () => live() ? t('liveConnected') :
    t(phase() === 'unavailable' ? 'liveDisconnected' : 'driveVisionStateConnecting');
  const disconnect = () => {
    if (live()) disconnectDemo();
    else startVision();
    setOpen(false);
  };

  return (
    <>
      <div class="live-drive-bar" role="group" aria-label={t('liveDemo')}>
        <Button size="sm" variant="weak" class="live-drive-diagnostics" aria-label={t('liveDiagnostics')}
          title={t('liveDiagnostics')} aria-haspopup="dialog" onClick={() => setOpen(true)}>
          <IconInfo class="cw-icon cw-icon--sm" />{t('liveDemo')}
        </Button>
        <SelectField class="live-drive-view" value={props.view} label={t('liveView')} options={options()}
          onChange={(value) => props.onView(value as DemoView)} />
        <Show when={phase() === 'unavailable'} fallback={
          <IconButton label={pause()} class="live-drive-pause" disabled={!live()} onClick={() => setDemoPaused(!demoPaused())}>
            <Show when={demoPaused()} fallback={<IconPause class="cw-icon cw-icon--sm" />}>
              <IconPlay class="cw-icon cw-icon--sm" />
            </Show>
          </IconButton>
        }>
          <IconButton class="live-drive-reconnect" label={t('liveReconnect')} onClick={startVision}>
            <IconReset class="cw-icon cw-icon--sm" />
          </IconButton>
        </Show>
        <IconButton class="live-drive-display" label={display()} onClick={cycleDisplayMode}>
          <IconDisplay class="cw-icon cw-icon--sm" />
        </IconButton>
        <IconButton class="live-drive-stop" label={t('liveStop')} onClick={props.onStop}>
          <IconClose class="cw-icon cw-icon--sm" />
        </IconButton>
      </div>
      <Dialog open={open()} title={t('liveDiagnostics')} closeLabel={t('close')} onClose={() => setOpen(false)}
        class="live-drive-dialog"
        footer={
          <>
            <Button size="sm" class="live-drive-fault" disabled={phase() === 'connecting'} onClick={disconnect}>
              {t(live() ? 'liveDisconnect' : 'liveReconnect')}
            </Button>
            <Button size="sm" variant="primary" onClick={() => setOpen(false)}>{t('driveLayoutDone')}</Button>
          </>
        }>
        <p class="cw-supporting-text">{t('liveAbout')}</p>
        <strong role="status">{connection()}</strong>
        <Button size="sm" class="live-drive-dialog-display" onClick={cycleDisplayMode}>
          <IconDisplay class="cw-icon cw-icon--sm" />{display()}
        </Button>
        <div class="live-drive-setting">
          <span>{t('prefVolume')}</span>
          <NumberField label={t('prefVolume')} min={0} max={100} unit="%" size="sm"
            value={Math.round(preferences().volume * 100)} onChange={value => setPreference('volume', value / 100)}
            decreaseLabel={t('settingsDecrease', { title: t('prefVolume') })}
            increaseLabel={t('settingsIncrease', { title: t('prefVolume') })}
            invalidLabel={t('numberInvalid')} cancelLabel={t('cancel')} applyLabel={t('save')} closeLabel={t('close')} />
        </div>
        <div class="live-drive-setting">
          <span>{t('driveLayoutHud')}</span>
          <Switch label={t('driveLayoutHud')} checked={webSettings().hudVisible} onChange={setHudVisible} />
        </div>
        <div class="live-drive-setting">
          <span>{t('liveExternal')}</span>
          <Switch label={t('liveExternal')} checked={externalNavigation()} onChange={setExternalNavigation} />
        </div>
        <div class="live-drive-setting">
          <span>{t('liveMapCondition')}</span>
          <SelectField class="live-map-condition" label={t('liveMapCondition')} value={mapReason()}
            options={mapReasons.map((value) => ({ value, label: t(mapMessages[value]) }))}
            onChange={(value) => setMapReason(value as MapReason)} />
        </div>
        <Show when={signals()}>{(data) =>
          <>
            <h3 class="cw-section-label">{t('liveSignals')}</h3>
            <dl class="live-drive-readings">
              <dt>{t('liveSource')}</dt><dd>{t(demoVideoFailed() ? 'liveNoVideo' : 'liveRoad')}</dd>
              <dt>{t('liveSessionTime')}</dt><dd>{Math.floor(demoSeconds())} s</dd>
              <dt>{t('liveSpeed')}</dt><dd>{driveSnapshot()?.telemetry?.speedKph} {t('driveSpeedUnit')}</dd>
              <dt>{t('driveMode')}</dt><dd>{t(data().latActive ? 'driveModeCruise' : 'driveModeManual')}</dd>
              <dt>{t('liveSteering')}</dt><dd>{data().steeringAngleDeg}°</dd>
              <dt>{t('liveAcceleration')}</dt><dd>{data().aEgo} m/s²</dd>
              <dt>{t('liveBrake')}</dt><dd>{t(data().brakePressed ? 'liveOn' : 'liveOff')}</dd>
              <dt>{t('liveBlinker')}</dt><dd>{t(data().leftBlinker ? 'driveNaviLeft' : data().rightBlinker ? 'driveNaviRight' : 'liveOff')}</dd>
              <dt>{t('liveLead')}</dt><dd>{driveSnapshot()?.telemetry?.lead.distanceM} m</dd>
              <dt>{t('liveTemp')}</dt><dd>{data().cpuTempMaxC} °C</dd>
              <dt>{t('livePressure')}</dt>
              <dd>{pressure()?.fl} · {pressure()?.fr} / {pressure()?.rl} · {pressure()?.rr} psi</dd>
              <dt>{t('depthDongle')}</dt><dd>{obd() || t('driveDisconnected')}</dd>
              <Show when={battery()}>{(pack) =>
                <>
                  <dt>{t('liveBattery')}</dt><dd>{pack().volt} V · {pack().power} kW · {pack().batt} °C</dd>
                  <dt>{t('liveTireTemp')}</dt><dd>{pack().temp.join(' · ')} °C</dd>
                  <dt>{t('liveLimits')}</dt><dd>{pack().limitOut} / {pack().limitIn} kW</dd>
                </>
              }
              </Show>
            </dl>
          </>
        }</Show>
        <a href="#/system/diagnostics/obd">{t('liveObd')}</a>
      </Dialog>
    </>
  );
}
