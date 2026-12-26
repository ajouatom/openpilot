import { Show } from 'solid-js';
import { Button, IconButton, IconNavigation, IconSearch } from '@carrot/ui';
import {
  DestinationPlan, activeDestination, destinationName, destinations,
  externalNavigation, mapboxConfigured, setCurrentDestination,
} from '@/entities/destinations';
import { demoActive, mapReason, setMapReason, visionPhase, type DriveNavigationSnapshot } from '@/entities/drive-state';
import { formatNumber, t } from '@/shared/i18n';
import { DriveEmptyState } from './DriveEmptyState';
import { mapMessages } from './DriveLiveBar';

export interface DriveNaviPaneProps {
  navigation: DriveNavigationSnapshot | null;
  mapbox?: boolean;
  onOpenDestination: (billing?: boolean) => void;
}

/** The workspace runs one lobby canvas whenever either visible pane is waiting. */
export function navigationPaneState(mapbox: boolean, hasRoute: boolean) {
  if (mapbox && !mapboxConfigured()) return 'key';
  if (!demoActive()) return 'offroad';
  if (visionPhase() === 'connecting') return 'waiting';
  if (visionPhase() !== 'live') return 'disconnected';
  if (mapbox && mapReason() !== 'ready') return mapReason();
  return hasRoute ? 'ready' : 'route';
}

export function DriveNaviPane(props: DriveNaviPaneProps) {
  const name = () => t(props.mapbox ? 'liveMapbox' : 'driveNaviTitle');
  const maneuverLabel = (maneuver: DriveNavigationSnapshot['maneuver']) =>
    t(maneuver === 'left' ? 'driveNaviLeft' : maneuver === 'right' ? 'driveNaviRight' : 'driveNaviStraight');
  const state = () => navigationPaneState(!!props.mapbox, !!props.navigation);
  const message = () => {
    const key = state();
    if (key === 'key') return t('destinationNoKey');
    if (key === 'waiting') return t('driveVisionStateConnecting');
    if (key === 'disconnected') return t('liveDisconnected');
    if (key === 'offroad') return t('liveMapOffroad');
    if (key === 'route') return t('liveRoute');
    return t(mapMessages[key]);
  };
  const placeName = () => {
    const place = activeDestination();
    return place ? destinationName(place) : name();
  };

  return (
    <section class={props.mapbox ? 'drive-pane drive-mapbox' : demoActive()
      ? 'drive-pane drive-navi' : 'drive-pane drive-navi drive-pane--empty'}
      aria-label={name()} data-map-status={state()}
      data-destination={activeDestination() ? (externalNavigation() ? 'external' : 'local') : undefined}>
      <Show when={props.mapbox || demoActive()} fallback={
        <DriveEmptyState variant="pane" name={placeName()}
          state={activeDestination() ? t(externalNavigation() ? 'destinationExternal' : 'destinationSelectedMock') : t('driveDisconnected')}
          hint={activeDestination() ? undefined : t('driveNaviNoData')} />
      }>
        <Show when={state() === 'ready' && props.navigation} fallback={
          <div class="live-map-wait">
            <strong>{name()}</strong>
            <p role="status">{message()}</p>
            <Show when={state() === 'route'}>
              <Button class="live-route-start" size="sm" onClick={() => setCurrentDestination(destinations[0])}>
                {t('liveRouteStart')}
              </Button>
            </Show>
            <Show when={state() === 'key'}>
              <a href="#/system/diagnostics?focus=mapbox-token">{t('destinationKey')}</a>
            </Show>
            <Show when={props.mapbox && mapReason() !== 'ready' && state() === mapReason()}>
              <Button size="sm" class="live-map-retry" onClick={() => setMapReason('ready')}>{t('liveMapRetry')}</Button>
            </Show>
            <div class="drive-navi__actions">
              <Button size="sm" class="drive-navi__search" aria-haspopup="dialog" onClick={() => props.onOpenDestination()}>
                {t('destinationSearch')}
              </Button>
              <Show when={props.mapbox}>
                <Button size="sm" variant="ghost" aria-haspopup="dialog" onClick={() => props.onOpenDestination(true)}>
                  {t('liveBilling')}
                </Button>
              </Show>
            </div>
          </div>
        }>
          {(navigation) => (
            <>
              <div class="drive-navi__map" role="img" aria-label={t('driveNaviMapLabel')}>
                <DestinationPlan place={activeDestination()} progress={navigation().progress} />
              </div>
              <div class="drive-pane__card drive-navi__guidance">
                <span class="drive-navi__maneuver" data-maneuver={navigation().maneuver} aria-hidden="true">
                  <IconNavigation class="cw-icon" />
                </span>
                <div class="drive-navi__copy">
                  <span class="drive-pane__eyebrow">{externalNavigation() ? t('destinationExternal') : name()} · {placeName()}</span>
                  <strong class="drive-navi__instruction">
                    {navigation().remainingM > 0
                      ? maneuverLabel(navigation().maneuver) + ' · ' + t('driveNaviAhead', { distance: navigation().distanceM })
                      : t('liveRouteEnd')}
                  </strong>
                  <span class="drive-navi__eta">
                    {t('liveRouteDistance', { distance: formatNumber(navigation().remainingM / 1000) })}
                    {' · '}{t('driveNaviEta', { minutes: navigation().etaMin })}
                  </span>
                </div>
                <IconButton class="drive-navi__search" label={t('destinationSearch')} aria-haspopup="dialog"
                  onClick={() => props.onOpenDestination()}>
                  <IconSearch />
                </IconButton>
              </div>
            </>
          )}
        </Show>
      </Show>
    </section>
  );
}
