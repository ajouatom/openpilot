import { Show, createMemo } from 'solid-js';
import { Button, IconCamera } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { DriveContentId } from '@/entities/web-settings/layout';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { fresh, type DeviceStream } from '../stream';
import type { Navi } from './navi/session';
import { NaviPane } from './navi/NaviPane';
import { MapPane } from './navi/MapPane';
import type { Road } from './road';
import { RoadVideo, type DisplayMode } from './RoadVideo';
import { roadCopy, visionName } from './road-copy';
import { Insights } from './Insights';
import { driveLabels } from './labels';

export function Pane(props: {
  content: DriveContentId;
  locale: Locale;
  stream: DeviceStream;
  hud: boolean;
  road?: Road;
  navi?: Navi;
  onDisplay?: (mode: DisplayMode) => void;
  features?: Capabilities;
  place?: string;
  openDestination?: (billing?: boolean) => void;
}) {
  const vision = () => props.content === 'vision';
  const live = () => vision() && props.road?.status() === 'live';
  const t = () => driveLayoutCopy[props.locale];
  const copy = () => driveLabels[props.locale];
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
          data-phase={live() ? 'live' : 'idle'}>
          <Show when={vision() && props.road} fallback={
            <Show when={vision()} fallback={
              <DriveBlank variant="pane" name={title()} state={copy().noRoute} hint={t().driveNaviNoData} />
            }>
              <DriveBlank variant="stage" name={visionName} action={start()} hint={props.features && copy().closed}
                state={available() ? copy().noVideo : copy().disconnected} />
            </Show>
          }>{road =>
            <RoadVideo road={road()} locale={props.locale} hud={props.hud} onDisplay={props.onDisplay} hint={hint()} />
          }</Show>
        </section>
      }>{features => <MapPane name={title()} locale={props.locale} features={features()} openDestination={props.openDestination} />}</Show>
      }>{navi => <NaviPane name={title()} locale={props.locale} navi={navi()} place={props.place} openDestination={props.openDestination} />}</Show>
    </Show>
  );
}
