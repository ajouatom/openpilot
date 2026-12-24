import { Show, createMemo } from 'solid-js';
import { Button, IconButton, IconCamera, IconInfo } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { DriveContentId } from '@/entities/web-settings/layout';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import type { DeviceStream } from '../stream';
import { fresh } from './frame-sync';
import type { Navi } from './navi/session';
import { NaviPane } from './navi/NaviPane';
import { MapPane } from './navi/MapPane';
import type { Road } from './road';
import { RoadVideo, type DisplayMode } from './RoadVideo';
import type { RoadStyle } from './overlay/style';
import { roadCopy, visionName } from './road-copy';
import { Insights } from './Insights';
import { driveLabels } from './labels';
import { cameraLabels } from './camera-labels';

export function Pane(props: {
  content: DriveContentId;
  locale: Locale;
  stream: DeviceStream;
  hud: boolean;
  road?: Road;
  diagnose?: () => void;
  navi?: Navi;
  roadStyle: RoadStyle;
  display?: DisplayMode;
  onDisplay?: (mode: DisplayMode) => void;
  features?: Capabilities;
  place?: string;
  openDestination?: (billing?: boolean) => void;
}) {
  const vision = () => props.content === 'vision';
  const live = () => vision() && props.road?.status() === 'live';
  const t = () => driveLayoutCopy[props.locale];
  const copy = () => driveLabels[props.locale];
  const camera = () => cameraLabels[props.locale];
  const diagnostics = () => (
    <Show when={vision() && props.diagnose}>
      <Show when={live()} fallback={
        <Button class="drive-camera__open" size="sm" aria-label={camera().title} aria-haspopup="dialog"
          onClick={props.diagnose}>{camera().open}</Button>
      }>
        <IconButton class="drive-camera__open" label={camera().title} aria-haspopup="dialog" onClick={props.diagnose}>
          <IconInfo class="cw-icon" />
        </IconButton>
      </Show>
    </Show>
  );
  // The readings are drawn over the video only. Without it, they just tell that the vehicle is there.
  const available = createMemo(() => !!fresh(props.stream()?.states.carState));
  const hint = () => available() ? undefined : t().driveVisionNoData;
  // Keep the start button where it will work, and say why it does not yet.
  const start = () => (
    <Button size="sm" variant="primary" class="drive-empty-state__btn" aria-label={roadCopy[props.locale].start} disabled>
      <IconCamera class="cw-icon cw-icon--sm" />
      <span>{roadCopy[props.locale].start}</span>
    </Button>
  );
  const title = () => vision() ? t().driveVisionTitle
    : props.content === 'mapbox' ? t().liveMapbox : t().driveContentNavigation;

  return (
    <Show when={props.content !== 'drive_insights'} fallback={
      <Insights sample={props.stream()?.states.carState} radar={props.stream()?.states.radarState} locale={props.locale} />
    }>
      <Show when={props.content === 'navigation' && props.navi} fallback={<Show
        when={props.content === 'mapbox' && supportsFeature(props.features, 'navigation_preview') && props.features} fallback={
        <section class="drive-pane drive-stage device-pane" aria-label={title()}
          data-phase={live() ? 'live' : 'idle'} data-display-mode={props.display ?? 'normal'}>
          <Show when={vision() && props.road} fallback={
            <Show when={vision()} fallback={
              <DriveBlank variant="pane" name={title()} state={copy().noRoute} hint={t().driveNaviNoData} />
            }>
              <DriveBlank variant="stage" name={visionName} action={start()} hint={props.features && copy().closed}
                state={available() ? copy().noVideo : copy().disconnected}>{diagnostics()}</DriveBlank>
            </Show>
          }>{road =>
            <RoadVideo road={road()} locale={props.locale} style={props.roadStyle} hud={props.hud}
              display={props.display ?? 'normal'} onDisplay={props.onDisplay} hint={hint()} diagnostics={diagnostics} />
          }</Show>
        </section>
      }>{features => <MapPane name={title()} locale={props.locale} features={features()} openDestination={props.openDestination} />}</Show>
      }>{navi => <NaviPane name={title()} locale={props.locale} navi={navi()} place={props.place} openDestination={props.openDestination} />}</Show>
    </Show>
  );
}
