import { Show, createEffect, createSignal } from 'solid-js';
import { Button, Dialog, IconLayout, IconNavigation, IconSound, IconSoundOff, registerDismissLayer } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { PreferencesSource } from '@carrot/device-entry';
import { orientationForSize } from '@/entities/web-settings/layout';
import { DriveLayoutDialog, driveLayoutCopy } from '@/features/configure-drive-layout/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveSurface } from '@/widgets/drive-workspace/presentation';
import { DriveDock } from '@/widgets/drive-workspace/tools';
import { DestinationView } from '../destination';
import { PlaybackPreferences } from '../preferences';
import { preferenceLabels } from '../preferences/labels';
import type { DeviceStream } from '../stream';
import { driveLabels } from './labels';
import type { createLayout } from './layout';
import { createRoad } from './road';
import { createNavi } from './navi/session';
import { Pane } from './Pane';
import '../../pages/drive/drive-page.css';
import './drive.css';

export function DriveView(props: {
  title: string;
  locale: Locale;
  source: PreferencesSource;
  layout: ReturnType<typeof createLayout>;
  stream: DeviceStream;
  features?: Capabilities;
}) {
  const { source, layout } = props;
  const t = () => driveLayoutCopy[props.locale];
  const copy = () => driveLabels[props.locale];
  const prefs = () => preferenceLabels[props.locale];
  const [orientation, setOrientation] = createSignal(orientationForSize(window.innerWidth, window.innerHeight));
  const canWatch = () => supportsFeature(props.features, 'create_drive_stream');
  const canNavigate = () => supportsFeature(props.features, 'navi_state') && supportsFeature(props.features, 'navi_media');
  function shows(content: 'vision' | 'navigation') {
    const view = layout.settings().layouts[orientation()];
    return (view.mode !== 'area_2' && view.area1 === content)
      || (view.mode !== 'area_1' && view.area2 === content);
  }
  const road = createRoad(props.stream, () => canWatch() && shows('vision'));
  const navi = createNavi(() => canNavigate() && shows('navigation'));
  const [panel, setPanel] = createSignal<'layout' | 'sound' | 'destination'>();
  const close = () => setPanel(undefined);
  const [fullscreen, setFullscreen] = createSignal(false);
  createEffect(fullscreen, active => active ? registerDismissLayer(() => setFullscreen(false)) : undefined);

  const failed = () => source.status() === 'loadError' || (source.status() === 'saveError'
    && /^(carrot_navi_|drive_hud_visible)/.test(source.lastField() ?? ''));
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
            display={source.data()?.vision_display_mode} />
        }>
        <Show when={!panel() && failed()}>
          <div class="device-drive__feedback" role="alert">
            {status()} <Button size="sm" onClick={source.refresh}>{prefs().retry}</Button>
          </div>
        </Show>
        <DriveDock label={t().driveWorkspaceTools} expandLabel={t().driveDockExpand}>
          {run => <>
            <Button variant="secondary" size="sm" class="drive-dock__btn drive-dock__btn--layout"
              aria-haspopup="dialog" aria-label={t().driveLayout} onClick={() => run(() => setPanel('layout'))}>
              <IconLayout class="cw-icon cw-icon--sm" />
              <span class="drive-dock__text">{t().driveLayout}</span>
            </Button>
            <Button variant="secondary" size="sm" class="drive-dock__btn drive-dock__btn--destination"
              aria-haspopup="dialog" aria-label={copy().destination} onClick={() => run(() => setPanel('destination'))}>
              <IconNavigation class="cw-icon cw-icon--sm" />
              <span class="drive-dock__text">{copy().destination}</span>
            </Button>
            <Show when={source.supported()}>
              <Button variant="secondary" size="sm" class="drive-dock__btn"
                aria-haspopup="dialog" aria-label={t().driveSound} onClick={() => run(() => setPanel('sound'))}>
                <Show when={source.data()?.web_sound_enabled} fallback={<IconSoundOff class="cw-icon cw-icon--sm" />}>
                  <IconSound class="cw-icon cw-icon--sm" />
                </Show>
                <span class="drive-dock__text">{t().driveSound}</span>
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
      <Show when={panel() === 'destination'}>
        <Dialog open wide title={copy().destination} closeLabel={prefs().close} onClose={close}>
          <DestinationView locale={props.locale} features={props.features} />
        </Dialog>
      </Show>
      <Show when={panel() === 'sound'}>
        <Dialog open title={prefs().drive} closeLabel={prefs().close} onClose={close}>
          <PlaybackPreferences source={source} locale={props.locale} drive />
        </Dialog>
      </Show>
    </div>
  );
}
