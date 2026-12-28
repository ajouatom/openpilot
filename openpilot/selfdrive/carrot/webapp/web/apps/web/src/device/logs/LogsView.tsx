import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { PreferencesSource } from '@carrot/device-entry';
import { ActionMenu, type ActionMenuItem, Button, SegmentedControl, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { labels as menus } from '../menus';
import { active, type JobInbox } from '../notifications/source';
import { ByTimeDialog } from './download/ByTime';
import { DownloadDialog } from './download/DownloadDialog';
import { downloadLabels } from './download/labels';
import { createRecordingCatalog } from './recordings/catalog';
import { Recordings } from './recordings/Recordings';
import { SegmentPlayer } from './replay/SegmentPlayer';
import { TripDialog } from './trip/TripDialog';
import { TransferDialog } from './upload/TransferDialog';
import { TransferHistory } from './upload/TransferHistory';
import { UploadDialog } from './upload/UploadDialog';
import { uploadLabels } from './upload/labels';
import { createLogCatalog, type LogCatalog } from './catalog';
import { createFrames } from './Frame';
import { labels, type Labels } from './labels';
import { logsHref, readLink, type LogsLink } from './link';
import { RecordStatus } from './PageStatus';
import { RouteCard } from './RouteCard';
import '../../pages/logs/logs.css';
import '../../pages/logs/ui/logs-record-card.css';
import '../../pages/logs/ui/logs-tabbar.css';
import './logs.css';

const recentLimits = [2, 5, 10];

export function LogsView(props: {
  locale: Locale; features: Capabilities; title: string; source: PreferencesSource; inbox: JobInbox;
  href: string; navigate: (href: string, replace?: boolean) => void;
}) {
  const link = createMemo(() => readLink(props.href));
  const oldest = createMemo(() => link().oldest);
  const sort = createMemo(() => oldest() ? 'asc' : 'desc');
  const hasRecordings = supportsFeature(props.features, 'read_screen_recordings');
  const hasRoutes = supportsFeature(props.features, 'read_dashcam_routes') && supportsFeature(props.features, 'read_dashcam_segments');
  const screen = createMemo(() => hasRecordings && (!hasRoutes || link().screen));
  const catalog = createLogCatalog(props.features, sort, () => screen() ? undefined : link().video);
  const recordings = createRecordingCatalog(sort);
  const frames = createFrames(props.features);
  const toast = createToast();
  const t = () => labels[props.locale];
  const upload = () => uploadLabels[props.locale];
  const count = () => screen() ? recordings.total() : catalog.routeTotal();
  const [transfers, showTransfers] = createSignal(false);
  const visit = (change: Partial<LogsLink>) =>
    props.navigate(logsHref({ screen: screen(), oldest: oldest(), ...change }), true);
  const player: Player = {
    link,
    href: (video, analysis, at) => logsHref({ screen: screen(), oldest: oldest(), video, analysis, at }),
    // Opening adds one Back step. Changes inside the player do not.
    open: (video, analysis, at) => props.navigate(player.href(video, analysis, at)),
    change: (video, analysis) => props.navigate(player.href(video, analysis), true),
    // Steps back to the list that opened the player, or replaces a direct link with its list.
    close: () => visit({}),
  };
  const sending = () => [...props.inbox.entries().values()].some(job => job.kind === 'log_upload' && active(job));

  let listed: string | undefined;
  createEffect(() => ({ screen: screen(), sort: sort() }), current => {
    toast.clear();
    if (current.screen) {
      recordings.refresh();
    } else if (listed !== current.sort || !catalog.routeTotal()) {
      listed = current.sort;
      catalog.refresh();
    }
  });

  const commands = (): ActionMenuItem[] => {
    const order = catalog.order();
    const items: ActionMenuItem[] = [
      { label: t().newest, checked: !oldest(), onSelect: () => visit({ oldest: false }) },
      { label: t().oldest, checked: oldest(), onSelect: () => visit({ oldest: true }) },
    ];
    if (!screen()) {
      items.push({
        label: t().newestSegment, checked: order === 'desc', onSelect: () => catalog.setOrder(order === 'desc' ? 'asc' : 'desc'),
      });
      if (catalog.canUpload) items.push(...recentLimits.map((recent, i) => {
        const label = upload().recent(recent);
        return { label, separatorBefore: i === 0, onSelect: () => catalog.openUpload({ source: { recent }, label }) };
      }));
      items.push({ label: downloadLabels[props.locale].byTime, separatorBefore: true, onSelect: () => catalog.openByTime() });
    }
    if (props.inbox.supported() && props.inbox.canReadUpload()) items.push({
      label: upload().history, separatorBefore: true, onSelect: () => showTransfers(true),
    });
    return items;
  };
  const tools = () => (
    <Show when={catalog.supported || hasRecordings}>
      <ActionMenu class={sending() ? 'logs-tools logs-tools--busy' : 'logs-tools'} label={t().tools} menuLabel={t().tools}
        items={commands()} />
    </Show>
  );
  const tabs = () => (
    <Show when={catalog.supported && hasRecordings}>
      <div class="logs-tabbar" data-filter="recordings">
        <SegmentedControl ariaLabel={t().filter} value={screen() ? 'screen' : 'dashcam'} size="sm" appearance="inset"
          class="cw-page-head__control logs-tabs" onChange={value => visit({ screen: value === 'screen' })}
          options={[
            { value: 'dashcam', label: menus[props.locale].logsFilterDashcam },
            { value: 'screen', label: menus[props.locale].logsFilterScreen },
          ]} />
      </div>
    </Show>
  );
  return (
    <div class="device-logs">
      <header class="cw-page-head logs-header">
        <div class="cw-page-head__main logs-header__main">
          <h1 class="cw-page-head__title logs-header__title">{props.title}</h1>
          <Show when={count() > 0}>
            <span class="cw-page-head__meta logs-header__meta">{t().routes(count())}</span>
          </Show>
          {tools()}
        </div>
        <div class="logs-header__actions">{tabs()}</div>
      </header>
      <Show when={screen()} fallback={
        <DashcamList {...props} catalog={catalog} frames={frames} t={t()} toast={toast} player={player} />
      }>
        <Recordings catalog={recordings} features={props.features} locale={props.locale} toast={toast} player={player}
          title={props.title} />
      </Show>
      <Show when={transfers()}>
        <TransferHistory inbox={props.inbox} locale={props.locale} close={() => showTransfers(false)} />
      </Show>
      <Show keyed when={catalog.byTime()}>{({ span }) =>
        <ByTimeDialog locale={props.locale} span={span} close={catalog.closeByTime} />
      }</Show>
      <Show when={!catalog.playback.item() && toast.message()}><Toast message={toast.message()} /></Show>
    </div>
  );
}

export type Player = {
  link: () => LogsLink;
  href: (video: string, analysis?: boolean, at?: number) => string;
  open: (video: string, analysis?: boolean, at?: number) => void;
  change: (video: string, analysis?: boolean) => void;
  close: () => void;
};

function DashcamList(props: {
  title: string; catalog: LogCatalog; frames: ReturnType<typeof createFrames>; t: Labels; toast: ReturnType<typeof createToast>;
  locale: Locale; source: PreferencesSource; inbox: JobInbox; player: Player;
}) {
  const { catalog, frames, toast, player } = props;
  return (
    <>
      <Show keyed when={catalog.trip()}>{route =>
        <TripDialog route={route} locale={props.locale} close={catalog.closeTrip}
          play={(item, startMs) => {
            catalog.closeTrip();
            player.open(item.segment, true, startMs / 1000);
          }} />
      }</Show>
      <Show when={catalog.playback.item()}>{item =>
        <SegmentPlayer item={item()} playlist={catalog.playback} convert={catalog.canConvert} locale={props.locale}
          source={props.source} t={props.t} player={player} message={toast.message()} posters={frames.thumbnail}
          covered={!!(catalog.upload() || catalog.sent() || catalog.download())}
          upload={catalog.canUpload ? source => catalog.openUpload(source) : undefined}
          download={catalog.canDownload ? source => catalog.openDownload(source) : undefined} />
      }</Show>
      <Show keyed when={catalog.upload()}>{({ source, label, done }) =>
        <UploadDialog selection={source} label={label} locale={props.locale} close={catalog.closeUpload}
          accepted={(id, drive) => {
            catalog.closeUpload();
            done?.();
            catalog.openSent(id, drive);
            void props.inbox.refresh();
          }} />
      }</Show>
      <Show keyed when={catalog.sent()}>{({ id, drive }) =>
        <TransferDialog id={id} drive={drive} inbox={props.inbox} locale={props.locale} close={catalog.closeSent} />
      }</Show>
      <Show keyed when={catalog.download()}>{({ source, done, single }) =>
        <DownloadDialog selection={source} single={!!single} convert={catalog.canConvert} locale={props.locale}
          close={catalog.closeDownload} done={done} />
      }</Show>
      <Show when={catalog.supported} fallback={<p role="status" class="logs-empty">{props.t.unsupported}</p>}>
        <Show when={catalog.recentError()}><div data-error="recent" role="alert">{props.t.recentError}</div></Show>
        <ul class="logs-records" aria-label={props.title}>
          <For each={catalog.routes()}>{route =>
            <RouteCard locale={props.locale} catalog={catalog} route={route} frames={frames} t={props.t} player={player} failed={toast.show} />
          }</For>
        </ul>
        <RecordStatus kind="routes" t={props.t} loading={catalog.loadingRoutes()} failed={catalog.routeError()}
          shown={catalog.routes().length} total={catalog.routeTotal()} load={catalog.loadRoutes} />
        <Show when={player.link().video && !catalog.playback.item()}>
          <Show when={catalog.playback.missing() || !catalog.canPlay}>
            <p class="logs-empty" role="status">{props.t.noPlayable}</p>
          </Show>
          <Show when={catalog.playback.failed()}>
            <div class="device-logs__status">
              <span role="alert">{props.t.segmentError}</span>
              <Button size="sm" onClick={catalog.playback.retry}>{props.t.retry}</Button>
            </div>
          </Show>
        </Show>
      </Show>
    </>
  );
}
