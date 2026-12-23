import { createSignal, createUniqueId, For, createEffect, Show } from 'solid-js';
import { supportsFeature, type Capabilities, type DashcamRoute, type DashcamSegment } from '@carrot/protocol';
import type { PreferencesSource } from '@carrot/device-entry';
import { DetailHeader } from '@/shared/ui/detail-header';
import { PlaybackPreferences, UploadPreference } from '../preferences';
import { preferenceLabels } from '../preferences/labels';
import { ActionMenu, type ActionMenuItem, Button, Checkbox, Dialog, IconDownload, IconSend, IconInsights, IconButton, IconBookmark, IconChevronDown, IconReset, IconSwap, SegmentedControl } from '@carrot/ui';
import { formatClock, formatDashcamTimeRange, formatScreenDuration, routeTitle } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { UploadDialog } from './upload/UploadDialog';
import { uploadLabels } from './upload/labels';
import { DownloadDialog } from './download/DownloadDialog';
import { downloadLabels } from './download/labels';
import { TripDialog } from './trip/TripDialog';
import { tripLabels } from './trip/labels';
import { SegmentPlayer } from './replay/SegmentPlayer';
import { labels as menus } from '../menus';
import { PageStatus } from './PageStatus';
import { createRecordingCatalog } from './recordings/catalog';
import { Recordings } from './recordings/Recordings';
import { createLogCatalog, type LogCatalog } from './catalog';
import { createFrames, Frame, frameEvents, type Frames } from './Frame';
import { labels, type Labels } from './labels';
import '../../pages/logs/ui/logs-record-card.css';
import './logs.css';

type View = { catalog: LogCatalog; t: Labels; frames: Frames };

function duration(item: DashcamRoute | DashcamSegment) {
  return item.start > 0 && item.end > item.start ? formatScreenDuration(item.end - item.start) : '';
}

function SegmentRow(props: View & { item: DashcamSegment }) {
  const { catalog, item } = props;
  const frame = frameEvents();
  const clock = formatClock(item.start);
  const number = () => props.t.segment(item.index + 1);
  const playable = item.video && catalog.canPlay;
  const recent = () => catalog.recent() === item.segment;
  const detail = () => [clock && number(), duration(item), !item.video && props.t.noVideo, recent() && props.t.recent]
    .filter(Boolean).join(' · ');
  const content = () => <>
    <span class="logs-segment-tile__thumb">
      <Frame frames={props.frames} segment={item.segment} video={item.video} active={frame.active()} play={playable} />
    </span>
    <span class="logs-segment-tile__copy">
      <strong class="cw-section-label logs-segment-tile__title">{clock || number()}</strong>
      <span class="logs-segment-tile__meta" title={item.segment}>{detail()}</span>
    </span>
  </>;
  return (
    <li class="logs-segment-tile" data-segment={item.segment} data-selected={String(catalog.selected(item))}
      data-recent={recent() ? 'true' : undefined} {...frame.events}>
      <Checkbox checked={catalog.selected(item)} onChange={() => catalog.toggleSegment(item)}
        ariaLabel={[number(), clock].filter(Boolean).join(' · ')} />
      <Show when={playable} fallback={<span class="logs-segment-tile__main">{content()}</span>}>
        <button class="logs-segment-tile__main" type="button" aria-haspopup="dialog"
          onClick={() => catalog.play(item)}>
          <span class="cw-visually-hidden">{props.t.play} </span>
          {content()}
        </button>
      </Show>
      <Show when={catalog.canMark}>
        <span class="logs-segment-tile__menu" data-mark={item.segment}>
          <IconButton size="sm" label={props.t.mark + ' · ' + number()} pressed={recent()}
            disabled={catalog.markingRecent()} onClick={() => catalog.markRecent(item)}>
            <IconBookmark class="cw-icon" />
          </IconButton>
        </span>
      </Show>
    </li>
  );
}

function Segments(props: View & { locale: Locale }) {
  const { catalog } = props;
  let list: HTMLUListElement | undefined;
  const order = () => catalog.order() === 'asc' ? 'desc' : 'asc';
  const sort = () => {
    if (list) list.scrollTop = 0;
    catalog.setOrder(order());
  };
  const jump = (event: KeyboardEvent) => {
    if (!list || event.defaultPrevented || event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
    if (event.key !== 'Home' && event.key !== 'End') return;
    const rows = list.querySelectorAll<HTMLElement>('[data-segment]');
    const row = rows[event.key === 'Home' ? 0 : rows.length - 1];
    const target = row?.querySelector<HTMLElement>(event.target instanceof HTMLButtonElement ? 'button' : 'input');
    if (target) {
      event.preventDefault();
      target.focus();
    }
  };
  return (
    <div class="logs-card__segments">
      <div class="logs-card__selection">
        <Checkbox class="logs-selection__all" disabled={!catalog.segmentTotal()}
          checked={catalog.allSelected() === true} indeterminate={catalog.allSelected() === 'mixed'}
          label={catalog.allSelected() === true ? props.t.deselectAll : props.t.selectAll} onChange={catalog.toggleAll} />
        <span class="logs-selection__summary">
          <span class="logs-selection__count" aria-live="polite" aria-atomic="true">
            {props.t.selected(catalog.selectedCount())}
          </span>
          <span class="logs-selection__fraction" aria-hidden="true">{catalog.selectedCount()} / {catalog.segmentTotal()}</span>
        </span>
        <Show when={catalog.canPlay}>
          <IconButton class="logs-selection__trip" size="sm" label={tripLabels[props.locale].title}
            aria-haspopup="dialog" onClick={catalog.openTrip}>
            <IconInsights class="cw-icon" />
          </IconButton>
        </Show>
        <Show when={catalog.canUpload}>
          <IconButton class="logs-selection__upload" size="sm" label={uploadLabels[props.locale].title}
            aria-haspopup="dialog" disabled={!catalog.selectedCount()} onClick={() => catalog.openUpload()}>
            <IconSend class="cw-icon" />
          </IconButton>
        </Show>
        <Show when={catalog.canDownload}>
          <IconButton class="logs-selection__download" size="sm" label={downloadLabels[props.locale].title}
            aria-haspopup="dialog" disabled={!catalog.selectedCount()} onClick={() => catalog.openDownload()}>
            <IconDownload class="cw-icon" />
          </IconButton>
        </Show>
        <span data-order={catalog.order()}>
          <Button variant="ghost" size="sm" onClick={sort} title={props.t.sort(props.t[order()])}
            aria-label={props.t[catalog.order()] + ' · ' + props.t.sort(props.t[order()])}>
            <IconSwap class="cw-icon cw-icon--sm" /><span>{props.t[catalog.order()]}</span>
          </Button>
        </span>
      </div>
      <ul class="logs-segment-list" ref={list} onKeyDown={jump}>
        <For each={catalog.segments()}>{item =>
          <SegmentRow catalog={catalog} item={item} frames={props.frames} t={props.t} />
        }</For>
        <Show when={catalog.loadingSegments() || catalog.segmentError() || catalog.hasMoreSegments() || !catalog.segmentTotal()}>
          <li>
            <PageStatus kind="segments" t={props.t} errorLabel={props.t.segmentError}
              emptyLabel={props.t.noSegments} moreLabel={props.t.moreSegments} loading={catalog.loadingSegments()} failed={catalog.segmentError()}
              empty={!catalog.segmentTotal()} more={catalog.hasMoreSegments()} load={catalog.loadSegments} />
          </li>
        </Show>
      </ul>
    </div>
  );
}

function RouteCard(props: View & { item: DashcamRoute; locale: Locale }) {
  const { catalog, item } = props;
  const id = createUniqueId();
  const frame = frameEvents();
  const expanded = () => catalog.expanded()?.route === item.route;
  const range = formatDashcamTimeRange(item.start, item.end);
  const date = range.split(' ')[0];
  const time = range.slice(date.length + 1) || formatClock(item.start);
  const title = routeTitle(item.route);
  const details = () => [props.t.segments(item.count), duration(item), !item.video && props.t.noVideo,
    !expanded() && catalog.recent().startsWith(item.route + '--') && props.t.recent].filter(Boolean).join(' · ');
  let card: HTMLElement | undefined;
  const toggle = () => {
    catalog.toggleRoute(item);
    requestAnimationFrame(() => {
      if (card?.isConnected && expanded()) card.scrollIntoView({ block: 'nearest' });
    });
  };
  return (
    <li>
      <article ref={card} class="logs-card logs-card--dashcam" data-record={item.route}
        aria-label={range || title} data-expanded={String(expanded())}>
        <div class="logs-card__media" {...frame.events}>
          <div class="logs-preview-wrap">
            <Frame frames={props.frames} segment={item.cover} video={item.video} active={frame.active()} />
          </div>
          <div class="logs-card__info">
            <h2 class="logs-card__title" title={item.route}>
              <span class="cw-supporting-text">{date && expanded() ? date + ' · ' + title : date || title}</span>
              <Show when={time}><strong class="cw-section-title">{time}</strong></Show>
              <span class="logs-card__duration">{details()}</span>
            </h2>
            <button type="button" class="logs-card__toggle" onClick={toggle} aria-controls={id}
              aria-expanded={expanded() ? 'true' : 'false'} aria-label={(expanded() ? props.t.hide : props.t.show) + ' · ' + (range || title)}>
              <span>{expanded() ? props.t.hide : props.t.show}</span>
              <IconChevronDown class="cw-icon cw-icon--sm" />
            </button>
          </div>
        </div>
        <div class="logs-card__body" id={id}>
          <Show when={expanded()}><Segments catalog={catalog} locale={props.locale} frames={props.frames} t={props.t} /></Show>
        </div>
      </article>
    </li>
  );
}

export function LogsView(props: {
  locale: Locale; features: Capabilities; title: string; source: PreferencesSource;
  parent?: { href: string; title: string }; sort: string | null;
  screen: boolean; switchTab: (screen: boolean) => void;
}) {
  const catalog = createLogCatalog(props.features, props.sort);
  const recordings = createRecordingCatalog();
  const hasRecordings = supportsFeature(props.features, 'read_screen_recordings');
  const screen = () => hasRecordings && (!catalog.supported || props.screen);
  const count = () => screen() ? recordings.total() : catalog.routeTotal();
  const tabs = () => [
    { value: 'dashcam', label: menus[props.locale].logsFilterDashcam },
    { value: 'screen', label: menus[props.locale].logsFilterScreen },
  ];
  createEffect(screen, selected => {
    if (selected) {
      catalog.playback.close();
      recordings.refresh();
    } else if (!catalog.routeTotal()) catalog.refresh();
  });
  const frames = createFrames(props.features);
  const t = () => labels[props.locale];
  const [options, setOptions] = createSignal(false);
  const upload = supportsFeature(props.features, 'read_upload_preference');
  const refreshing = () => screen() ? recordings.loading() : catalog.loadingRoutes() || catalog.markingRecent();
  const refresh = () => screen() ? recordings.refresh() : catalog.refresh();
  const commands = (): ActionMenuItem[] => {
    const items: ActionMenuItem[] = [{ label: t().refresh, onSelect: refresh, disabled: refreshing() }];
    if (catalog.canUpload) items.push({ label: uploadLabels[props.locale].recent, onSelect: catalog.sendRecent });
    if (props.source.supported() || upload) items.push({ label: t().options, onSelect: () => setOptions(true) });
    return items;
  };
  const actions = () => (
    <div class="device-logs__actions">
      <Show when={!screen() && commands().length > 1} fallback={
        <span data-action="refresh">
          <IconButton label={screen() ? t().refreshRecordings : t().refresh} onClick={refresh} disabled={refreshing()}>
            <IconReset class="cw-icon" />
          </IconButton>
        </span>
      }>
        <ActionMenu class="logs-tools" label={t().tools} menuLabel={t().tools} items={commands()} />
      </Show>
      <Show when={catalog.supported && hasRecordings}>
        <div data-filter="recordings">
          <SegmentedControl ariaLabel={t().filter} options={tabs()} value={screen() ? 'screen' : 'dashcam'}
            class="cw-page-head__control" size="sm" appearance="inset" onChange={value => props.switchTab(value === 'screen')} />
        </div>
      </Show>
    </div>
  );
  return (
    <div class="device-logs">
      <Show when={props.parent} fallback={
        <header class="cw-page-head">
          <div class="cw-page-head__main">
            <h1 class="cw-page-head__title">{props.title}</h1>
            <Show when={count() > 0}>
              <span class="cw-page-head__meta">{screen() ? t().recordings(count()) : t().routes(count())}</span>
            </Show>
          </div>
          {actions()}
        </header>
      }>{parent =>
        <DetailHeader title={props.title} backLabel={parent().title} back={parent().href}>{actions()}</DetailHeader>
      }</Show>
      <Show when={screen()} fallback={<DashcamList catalog={catalog} frames={frames} t={t()}
        source={props.source} locale={props.locale} upload={upload} options={options()} closeOptions={() => setOptions(false)}
        features={props.features} />}>
        <Recordings catalog={recordings} features={props.features} locale={props.locale} />
      </Show>
    </div>
  );
}

function DashcamList(props: View & {
  locale: Locale; source: PreferencesSource; features: Capabilities;
  upload: boolean; options: boolean; closeOptions: () => void;
}) {
  const { catalog, frames } = props;
  const t = () => props.t;
  return (
    <>
      <Show keyed when={catalog.trip()}>{route =>
        <TripDialog route={route} locale={props.locale} source={props.source} close={catalog.closeTrip} />
      }</Show>
      <Show when={catalog.playback.item()}>{item =>
        <SegmentPlayer item={item()} playlist={catalog.playback} locale={props.locale} source={props.source}
          t={t()} close={catalog.playback.close}
          upload={catalog.canUpload ? () => catalog.openUpload(item()) : undefined}
          download={catalog.canDownload ? () => catalog.openDownload(item()) : undefined} />
      }</Show>
      <Show keyed when={catalog.upload()}>{selection =>
        <UploadDialog selection={selection} locale={props.locale} close={catalog.closeUpload} />
      }</Show>
      <Show keyed when={catalog.download()}>{selection =>
        <DownloadDialog selection={selection} locale={props.locale} close={catalog.closeDownload} />
      }</Show>
      <Show when={props.options}>
        <Dialog open title={t().options} closeLabel={preferenceLabels[props.locale].close} onClose={props.closeOptions}>
          <Show when={props.source.supported()}>
            <PlaybackPreferences source={props.source} locale={props.locale} drive={false} />
          </Show>
          <Show when={props.upload}><UploadPreference locale={props.locale} features={props.features} /></Show>
        </Dialog>
      </Show>
      <Show when={catalog.supported} fallback={<p role="status">{t().unsupported}</p>}>
        <Show when={catalog.recentError()}><div data-error="recent" role="alert">{t().recentError}</div></Show>
        <ul class="logs-records">
          <For each={catalog.routes()}>{item =>
            <RouteCard locale={props.locale} catalog={catalog} item={item} frames={frames} t={t()} />
          }</For>
        </ul>
        <PageStatus kind="routes" t={t()} errorLabel={t().routeError}
          emptyLabel={t().noRoutes} moreLabel={t().moreRoutes} loading={catalog.loadingRoutes()} failed={catalog.routeError()}
          empty={!catalog.routeTotal()} more={catalog.hasMoreRoutes()} load={catalog.loadRoutes} />
      </Show>
    </>
  );
}
