import { Show, createEffect, createSignal } from 'solid-js';
import { Button, IconLayout, IconNavigation, IconRecord, IconSound, IconSoundOff, Spinner, Toast, registerDismissLayer } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { PreferencesSource } from '@carrot/device-entry';
import { orientationForSize } from '@/entities/web-settings/layout';
import { DriveLayoutDialog, driveLayoutCopy } from '@/features/configure-drive-layout/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { DriveSurface } from '@/widgets/drive-workspace/presentation';
import { DriveDock } from '@/widgets/drive-workspace/tools';
import { createCurrentDestination } from '../destination/current';
import { DestinationDialog } from '../destination/DestinationDialog';
import { labels as destinationLabels } from '../destination/labels';
import { PlaybackPreferences } from '../preferences';
import { preferenceLabels } from '../preferences/labels';
import type { Recording } from '../recording';
import type { createPlayback } from '../sound';
import type { DeviceStream } from '../stream';
import { driveLabels } from './labels';
import { toolsLabels } from './tools-labels';
import type { createLayout } from './layout';
import { createRoad } from './road';
import { createRoadStyle } from './overlay/style';
import { createNavi } from './navi/session';
import { Pane } from './Pane';
import { CameraDialog } from './CameraDialog';
import '../../pages/drive/drive-page.css';
import './drive.css';

export function DriveView(props: {
  title: string;
  locale: Locale;
  source: PreferencesSource;
  layout: ReturnType<typeof createLayout>;
  stream: DeviceStream;
  recording: Recording;
  sound: ReturnType<typeof createPlayback>;
  features?: Capabilities;
  /** Popup named by the address, until this view takes it over. */
  link: string | null;
  takeLink: () => void;
}) {
  const { source, layout, recording } = props;
  const t = () => driveLayoutCopy[props.locale];
  const copy = () => driveLabels[props.locale];
  const prefs = () => preferenceLabels[props.locale];
  const tools = () => toolsLabels[props.locale];
  const recordLabel = () => recording.active() ? tools().recording : tools().record;
  // The name stays short. Hovering tells whether the device reports a state at all.
  const recordAction = () => recording.active() === undefined ? tools().unavailable
    : recording.active() ? tools().stop : tools().start;
  const [orientation, setOrientation] = createSignal(orientationForSize(window.innerWidth, window.innerHeight));
  const direct = () => supportsFeature(props.features, 'road_video');
  const canWatch = () => direct() || supportsFeature(props.features, 'create_drive_stream');
  const soundOn = () => !!source.data()?.web_sound_enabled;
  const canNavigate = () => supportsFeature(props.features, 'navi_state') && supportsFeature(props.features, 'navi_media');
  function shows(content: 'vision' | 'navigation') {
    const view = layout.settings().layouts[orientation()];
    return (view.mode !== 'area_2' && view.area1 === content)
      || (view.mode !== 'area_1' && view.area2 === content);
  }
  const road = createRoad(props.stream, () => canWatch() && shows('vision'), direct);
  const navi = createNavi(() => canNavigate() && shows('navigation'), () => supportsFeature(props.features, 'navi_diagnostic'));
  const canDiagnose = () => supportsFeature(props.features, 'read_camera_status');
  const [panel, setPanel] = createSignal<'layout' | 'destination' | 'billing' | 'camera'>();
  const close = () => setPanel(undefined);
  const place = createCurrentDestination(() => props.features);
  const destinationTitle = () => [copy().destination, place.name()].filter(Boolean).join(' · ');
  const canChoose = () => supportsFeature(props.features, 'read_destination');
  const openDestination = (billing = false) => setPanel(billing ? 'billing' : 'destination');
  const closeDestination = () => { close(); void place.refresh(); };
  const toast = createToast();
  createEffect(recording.message, message => {
    if (!message) return;
    if (recording.pending()) return toast.clear();
    // Without a status feed the device may still be recording. That case keeps its stop button on screen.
    if (recording.canWithdraw()) return;
    toast.show(message === 'refused' ? recording.starting() ? tools().startFailed : tools().stopFailed : tools()[message as 'timeout' | 'unknown']);
    recording.dismiss();
  });
  async function toggleSound() {
    if (source.status() === 'saving' || !source.writable()) return toast.show(source.writable() ? prefs().saving : prefs().readOnly);
    toast.clear();
    const enabled = !soundOn();
    // Unlock during the gesture. Playback still follows the saved preference.
    if (enabled) props.sound.unlock();
    const saved = await source.save('web_sound_enabled', enabled);
    if (!saved && enabled && !soundOn()) return props.sound.stopSample();
    const status = enabled && props.sound.status();
    if (status === 'unsupported' || status === 'failed') toast.show(tools()[status]);
  }
  // A direct link opens the same popup as the dock. Drop the selector from the
  // address first, so Back, full screen and focus return work the same way.
  let linked: 'layout' | 'destination' | 'billing' | undefined;
  createEffect(() => props.link, link => {
    if (link === 'layout' || link === 'destination' || link === 'billing') {
      linked = link;
      props.takeLink();
    } else if (linked) {
      setPanel(linked);
      linked = undefined;
    }
  });
  const roadStyle = createRoadStyle(() => props.features, () => road.status() === 'live');
  const [fullscreen, setFullscreen] = createSignal(false);
  createEffect(fullscreen, active => active ? registerDismissLayer(() => setFullscreen(false)) : undefined);

  const failed = () => source.status() === 'loadError' || (source.status() === 'saveError'
    && /^(carrot_navi_|drive_hud_visible|vision_display_mode|web_sound_enabled)/.test(source.lastField() ?? ''));
  const status = () => {
    if (!source.supported()) return copy().temporary;
    if (source.status() === 'loading') return prefs().loading;
    if (source.status() === 'saving') return prefs().saving;
    if (failed()) return source.status() === 'loadError' ? prefs().loadError : prefs().unknown;
    if (!layout.stored() || !source.writable()) return prefs().readOnly;
  };
  return (
    <div class="drive-page">
      <h1 class="drive-page__heading">{props.title}</h1>
      <DriveSurface layouts={layout.settings().layouts} onRatio={layout.resize} ratioDisabled={layout.disabled()}
        onOrientationChange={setOrientation} dividerLabel={t().driveDividerLabel}
        expandLabel={t().liveExpandDrive} restoreLabel={t().liveRestoreDrive}
        ambientActive={view => view.mode === 'split'
          ? !navi.playing() || road.status() !== 'live' : !navi.playing() && road.status() !== 'live'}
        fullscreen={fullscreen()} onFullscreenChange={setFullscreen}
        renderPane={content =>
          <Pane content={content()} stream={props.stream} locale={props.locale} hud={layout.settings().hudVisible}
            road={canWatch() ? road : undefined} navi={canNavigate() ? navi : undefined}
            diagnose={canDiagnose() ? () => setPanel('camera') : undefined}
            roadStyle={roadStyle()} display={source.data()?.vision_display_mode}
            onDisplay={source.writable() && source.status() !== 'saving'
              ? mode => void source.save('vision_display_mode', mode) : undefined} features={props.features}
            place={place.name()} openDestination={canChoose() ? openDestination : undefined} />
        }>
        <Show when={!panel() && (failed() || recording.canWithdraw())}>
          <div class="device-drive__feedback">
            <Show when={failed()}>
              <div class="app-prefs-group__actions" role="alert">
                {status()} <Button size="sm" onClick={source.refresh}>{prefs().retry}</Button>
              </div>
            </Show>
            <Show when={recording.canWithdraw()}>
              <div class="app-prefs-group__actions" data-recording={recording.message()}>
                <span role="status">{recording.message() === 'timeout' ? tools().timeout : tools().unknown}</span>
                <Button size="sm" onClick={recording.withdraw}>{tools().stop}</Button>
                <Button size="sm" onClick={recording.dismiss}>{prefs().close}</Button>
              </div>
            </Show>
          </div>
        </Show>
        <DriveDock autoCollapse={road.status() === 'live'} label={t().driveWorkspaceTools} expandLabel={t().driveDockExpand}
          status={<>
            <IconNavigation class={place.name() ? 'drive-dock-handle__icon drive-dock-handle__icon--active' : 'drive-dock-handle__icon'} />
            <Show when={source.supported()}>
              <Show when={soundOn()} fallback={<IconSoundOff class="drive-dock-handle__icon" />}>
                <IconSound class="drive-dock-handle__icon drive-dock-handle__icon--active" />
              </Show>
            </Show>
            <Show when={recording.active()}><IconRecord class="drive-dock-handle__icon drive-dock-handle__icon--record" /></Show>
          </>}>
          {run => <>
            <Button variant="secondary" size="sm" class="drive-dock__btn drive-dock__btn--layout"
              aria-haspopup="dialog" aria-label={t().driveLayout} onClick={() => run(() => setPanel('layout'))}>
              <IconLayout class="cw-icon cw-icon--sm" />
              <span class="drive-dock__text">{t().driveLayout}</span>
            </Button>
            <Button variant="secondary" size="sm" class="drive-dock__btn drive-dock__btn--destination"
              aria-haspopup="dialog" aria-label={copy().destination} title={destinationTitle()} onClick={() => run(openDestination)}>
              <IconNavigation class={place.name() ? 'cw-icon--sm drive-dock__destination-active' : 'cw-icon--sm'} />
              <span class="drive-dock__text">{copy().destination}</span>
            </Button>
            <Show when={source.supported()}>
              <Button variant="secondary" size="sm" class="drive-dock__btn"
                aria-label={t().driveSound} pressed={soundOn()} onClick={() => run(() => void toggleSound())}>
                <Show when={soundOn()} fallback={<IconSoundOff class="cw-icon cw-icon--sm" />}>
                  <IconSound class="cw-icon cw-icon--sm" />
                </Show>
                <span class="drive-dock__text">{t().driveSound}</span>
              </Button>
            </Show>
            <Show when={recording.supported()}>
              <Button variant="secondary" size="sm" class="drive-dock__btn drive-dock__btn--record"
                aria-label={recordLabel()} title={recordAction()} pressed={recording.active()}
                disabled={recording.pending()} onClick={() => run(recording.toggle)}>
                <Show when={recording.pending()} fallback={<IconRecord class="cw-icon cw-icon--sm" />}>
                  <Spinner size="sm" />
                </Show>
                <span class="drive-dock__text">{recordLabel()}</span>
              </Button>
            </Show>
          </>}
        </DriveDock>
      </DriveSurface>
      <DriveLayoutDialog open={panel() === 'layout'} activeOrientation={orientation()} locale={props.locale}
        settings={layout.settings()} disabled={layout.disabled()} onChange={layout.change} onClose={close}
        status={<Show when={status()}><div class="app-prefs-group__actions" role="status">{status()}
          <Show when={failed()}><Button size="sm" onClick={source.refresh}>{prefs().retry}</Button></Show>
        </div></Show>} />
      <Show when={panel() === 'camera' && canDiagnose()}>
        <CameraDialog locale={props.locale} features={props.features} road={road} close={close}>
          <Show when={source.supported()}>
            <PlaybackPreferences source={source} locale={props.locale} drive sound={props.sound} />
          </Show>
        </CameraDialog>
      </Show>
      <DestinationDialog open={panel() === 'destination' || panel() === 'billing'} billing={panel() === 'billing'}
        external={navi.guidance()?.navigationStatus?.guidanceActive === true} locale={props.locale} features={props.features}
        onSaved={() => { closeDestination(); toast.show(destinationLabels[props.locale].saved); }} onClose={closeDestination} />
      <Toast message={toast.message()} />
    </div>
  );
}
