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

const gears: Record<string, string> = {
  park: 'P', drive: 'D', neutral: 'N', reverse: 'R', sport: 'S', low: 'L', brake: 'B', eco: 'E', manumatic: 'M',
};
const kmh = (value?: number | null) => value == null ? undefined : Math.round(value * 3.6);

function Stat(props: { name: string; label: string; value?: number | string | null; unit?: string }) {
  return (
    <Show when={props.value != null}>
      <div class="drive-hud__stat">
        <dt>{props.label}</dt>
        <dd data-reading={props.name}>{props.value}{props.unit && ' ' + props.unit}</dd>
      </div>
    </Show>
  );
}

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
  // Over the video the HUD shows the matched frame instead of the latest reading.
  const readings = () => props.stream()?.states;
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
  const car = createMemo(() => {
    const payload = fresh(readings()?.carState);
    return payload && 'vEgo' in payload ? payload : undefined;
  });
  const curvature = createMemo(() => {
    const payload = fresh(readings()?.controlsState);
    return payload && 'curvature' in payload ? payload.curvature : undefined;
  });
  const speed = () => kmh(car()?.vEgo);
  const gear = () => gears[car()?.gearShifter ?? ''];
  const steering = () => car()?.steeringAngleDeg;
  const acceleration = () => car()?.aEgo;
  const cruise = () => kmh(car()?.cruiseSpeedMps);
  const available = () => [speed(), gear(), steering(), acceleration(), cruise(), curvature()].some(value => value != null);
  const hint = () => available() ? undefined : t().driveVisionNoData;
  // Keep the start button where it will work, and say why it does not yet.
  const start = () => (
    <Button size="sm" variant="primary" class="drive-empty-state__btn" aria-label={roadCopy[props.locale].start} disabled>
      <IconCamera class="cw-icon cw-icon--sm" />
      <span>{roadCopy[props.locale].start}</span>
    </Button>
  );
  const format = createMemo(() => new Intl.NumberFormat(props.locale, { maximumFractionDigits: 2 }).format);
  const precise = createMemo(() => new Intl.NumberFormat(props.locale, { maximumFractionDigits: 5 }).format);
  const reading = (value?: number | null) => value == null ? undefined : format()(value);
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
          <Show when={vision() && !live() && props.hud && available()}>
            <section class="drive-hud__cluster" aria-label={t().driveHudLabel}>
              <Show when={speed() != null}>
                <div class="drive-hud__speed-row" aria-label={t().liveSpeed} role="group">
                  <span class="drive-hud__speed-value" data-reading="speed">{speed()}</span>
                  <span class="drive-hud__speed-unit">{t().driveSpeedUnit}</span>
                </div>
              </Show>
              <dl class="drive-hud__stats">
                <Stat name="gear" label={copy().gear} value={gear()} />
                <Stat name="cruise" label={copy().cruise} value={cruise()} unit={t().driveSpeedUnit} />
                <Stat name="steering" label={t().liveSteering} value={reading(steering())} unit="°" />
                <Stat name="acceleration" label={t().liveAcceleration} value={reading(acceleration())} unit="m/s²" />
                <Stat name="curvature" label={copy().curvature} value={curvature() == null ? undefined : precise()(curvature()!)} unit="m⁻¹" />
              </dl>
            </section>
          </Show>
        </section>
      }>{features => <MapPane name={title()} locale={props.locale} features={features()} openDestination={props.openDestination} />}</Show>
      }>{navi => <NaviPane name={title()} locale={props.locale} navi={navi()} place={props.place} openDestination={props.openDestination} />}</Show>
    </Show>
  );
}
