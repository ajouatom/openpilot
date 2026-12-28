import { createEffect, createSignal, createUniqueId, For, onCleanup, onSettled, Show } from 'solid-js';
import type { DashcamRoute, DashcamSegment } from '@carrot/protocol';
import {
  ActionMenu, type ActionMenuItem, Button, Checkbox, IconButton, IconCheck, IconChevronDown, IconClose, IconDownload,
  IconInsights, IconPlay, IconSend, Skeleton,
} from '@carrot/ui';
import { formatClock, formatDashcamTimeRange, formatScreenDuration, routeTitle } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { downloadLabels } from './download/labels';
import { tripLabels } from './trip/labels';
import { uploadLabels } from './upload/labels';
import type { LogCatalog, Transfer } from './catalog';
import type { Player } from './LogsView';
import { Frame, frameEvents, type Frames } from './Frame';
import type { Labels } from './labels';
import { PageStatus } from './PageStatus';
import type { Segments } from './segments';
import type { SegmentSelection } from './snapshot';

type View = { catalog: LogCatalog; player: Player; t: Labels; locale: Locale; frames: Frames; route: DashcamRoute; segments: Segments };

function duration(item: DashcamRoute | DashcamSegment) {
  return item.start > 0 && item.end > item.start ? formatScreenDuration(item.end - item.start) : '';
}

type List = View & {
  /** A list in use stays open when the window becomes narrow. */
  keepOpen: () => void;
};

function SegmentRow(props: List & { item: DashcamSegment }) {
  const { catalog, segments, item } = props;
  const frame = frameEvents();
  const number = () => props.t.segment(item.index + 1);
  const clock = formatClock(item.start);
  const time = () => clock || number();
  const playable = item.video && catalog.canPlay;
  const recent = () => catalog.recent() === item.segment;
  const details = () => [clock && number(), duration(item)].filter(Boolean).join(' · ');
  const play = (analysis: boolean) => {
    const page = segments.page();
    if (page) catalog.playback.know(item, props.route.route, page);
    props.player.open(item.segment, analysis);
  };
  const send = () => {
    const source = segments.captureItem(item);
    if (source) catalog.openUpload({ source });
  };
  const save = () => {
    const source = segments.captureItem(item);
    if (source) catalog.openDownload({ source, single: true });
  };
  const menu = () => {
    const items: ActionMenuItem[] = [];
    if (playable) items.push(
      { label: props.t.play, onSelect: () => play(false) },
      { label: props.t.analysis, onSelect: () => play(true) },
    );
    const transfers: ActionMenuItem[] = [];
    if (catalog.canUpload) transfers.push({ label: uploadLabels[props.locale].send, onSelect: send });
    if (catalog.canDownload) transfers.push({ label: downloadLabels[props.locale].save, onSelect: save });
    if (item.start > 0) transfers.push({ label: downloadLabels[props.locale].byTime, onSelect: () => catalog.openByTime(item) });
    return [...items, ...transfers.map((entry, i) => ({ ...entry, separatorBefore: i === 0 && items.length > 0 }))];
  };
  return (
    <li class="logs-segment-tile" data-segment={item.segment} data-selected={segments.selected(item) ? 'true' : undefined}
      data-recent={recent() ? 'true' : undefined} {...frame.events}>
      <Checkbox checked={segments.selected(item)} onChange={checked => {
        if (checked) props.keepOpen();
        segments.toggle(item);
      }}
        ariaLabel={props.t.selectSegment(time())} />
      <button type="button" class="logs-segment-tile__main logs-segment-play" disabled={!playable} aria-haspopup="dialog"
        onClick={() => play(false)}>
        <span class="logs-segment-tile__thumb" aria-hidden="true">
          <Frame frames={props.frames} segment={item.segment} video={item.video} active={frame.active()} />
          <Show when={playable}><IconPlay class="cw-icon cw-icon--sm" /></Show>
        </span>
        <span class="logs-segment-tile__copy">
          <strong class="cw-section-label logs-segment-tile__title">{time()}</strong>
          <Show when={recent()}>
            <span class="logs-recent" role="img" aria-label={props.t.recent} title={props.t.recent}>
              <IconCheck class="cw-icon--sm" />
            </span>
          </Show>
          <span class="logs-segment-tile__meta" title={item.segment}>{details()}</span>
        </span>
        <span class="logs-segment-tile__action-label">{playable ? props.t.play : props.t.noPlayable}</span>
      </button>
      <Show when={menu().length}>
        <ActionMenu class="logs-segment-tile__menu" label={props.t.segmentActions(time())} menuLabel={props.t.actions} items={menu()} />
      </Show>
    </li>
  );
}

function SegmentList(props: List & { scroll: { top: number } }) {
  const { catalog, segments, scroll } = props;
  let body: HTMLElement | undefined;
  let list: HTMLUListElement | undefined;
  onSettled(() => { if (list) list.scrollTop = scroll.top; });
  createEffect(catalog.order, (_, previous) => {
    if (previous !== undefined && list) list.scrollTop = 0;
  });
  const jump = (event: KeyboardEvent) => {
    if (!list || event.defaultPrevented || event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
    if (event.key !== 'Home' && event.key !== 'End') return;
    const { target } = event;
    if (!(target instanceof HTMLElement) || target.closest('[role="menu"]')) return;
    const rows = list.querySelectorAll<HTMLElement>('[data-segment]');
    const row = rows[event.key === 'Home' ? 0 : rows.length - 1];
    // Preserve the control column when jumping within a long trip.
    const column = target.matches('button[aria-haspopup="menu"]') ? 'button[aria-haspopup="menu"]'
      : target.matches('.logs-segment-play') ? '.logs-segment-play:enabled' : 'input';
    const control = row?.querySelector<HTMLElement>(column) ?? row?.querySelector('input');
    if (!control) return;
    event.preventDefault();
    control.focus({ preventScroll: true });
    row.scrollIntoView({ block: 'nearest' });
  };
  const clear = () => {
    segments.clear();
    // The bulk buttons turn off, so focus needs a new home. Do not move a scrolled list back to row one.
    window.setTimeout(() => {
      const target = list?.scrollTop ? body?.querySelector<HTMLElement>('.logs-selection__all input')
        : list?.querySelector<HTMLElement>('input[type="checkbox"]');
      target?.focus({ preventScroll: true });
    });
  };
  const send = () => {
    const source = segments.captureSelected();
    if (source) catalog.openUpload({ source, done: clear });
  };
  const save = () => {
    const source = segments.captureSelected();
    if (source) catalog.openDownload({ source, done: clear });
  };
  const upload = () => uploadLabels[props.locale];
  const download = () => downloadLabels[props.locale];
  // Landmarks of neighbouring trips need distinct names.
  const name = [formatDashcamTimeRange(props.route.start, props.route.end) || routeTitle(props.route.route),
    props.t.segmentList(props.route.count)].join(' · ');
  return (
    <section ref={body} class="logs-card__segments" aria-label={name}>
      <div class="logs-card__selection" role="group" aria-label={props.t.segmentList(props.route.count)}>
        <Checkbox class="logs-selection__all" disabled={!segments.total()}
          checked={segments.allSelected() === true} indeterminate={segments.allSelected() === 'mixed'}
          label={segments.allSelected() === true ? props.t.deselectAll : props.t.selectAll}
          onChange={() => {
            if (segments.allSelected() === true) return clear();
            props.keepOpen();
            segments.toggleAll();
          }} />
        <span class="logs-selection__summary">
          <span class="logs-selection__count" aria-live="polite" aria-atomic="true">
            {props.t.selected(segments.selectedCount())}
          </span>
          <span class="logs-selection__fraction" aria-hidden="true">{segments.selectedCount()} / {props.route.count}</span>
        </span>
        <Show when={catalog.canPlay}>
          <IconButton class="logs-selection__trip" size="sm" label={tripLabels[props.locale].title}
            aria-haspopup="dialog" onClick={() => catalog.openTrip(props.route)}>
            <IconInsights class="cw-icon" />
          </IconButton>
        </Show>
        <Show when={catalog.canUpload}>
          <Button size="sm" variant="ghost" class="logs-selection__send" aria-haspopup="dialog"
            aria-label={upload().title} title={upload().title} disabled={!segments.selectedCount()} onClick={send}>
            <IconSend class="cw-icon--sm" /><span>{upload().send}</span>
          </Button>
        </Show>
        <Show when={catalog.canDownload}>
          <Button size="sm" variant="ghost" class="logs-selection__download" aria-haspopup="dialog"
            aria-label={download().title} title={download().title} disabled={!segments.selectedCount()} onClick={save}>
            <IconDownload class="cw-icon--sm" /><span>{download().save}</span>
          </Button>
        </Show>
        <Button size="sm" variant="ghost" class="logs-selection__cancel" aria-label={props.t.clear} title={props.t.clear}
          disabled={!segments.selectedCount()} onClick={clear}>
          <IconClose class="cw-icon--sm" />
        </Button>
      </div>
      <ul ref={list} class="logs-segment-list" onKeyDown={jump}
        onScroll={event => { scroll.top = event.currentTarget.scrollTop; }}>
        <For each={segments.items()}>{item => <SegmentRow {...props} item={item} />}</For>
        <Show when={!segments.page() && !segments.failed()}>
          {/* Reserve the expanded height before scrollIntoView, even on a slow connection. */}
          <For each={Array.from({ length: Math.min(catalog.wide() ? 3 : 10, props.route.count) })}>{() =>
            <li class="logs-segment-tile device-logs__row-loading"><Skeleton shape="text" /></li>
          }</For>
        </Show>
        <Show when={segments.failed() || segments.page()}>
          <li class="device-logs__more">
            <PageStatus kind="segments" t={props.t} errorLabel={props.t.segmentError} emptyLabel={props.t.noSegments}
              moreLabel={props.t.moreSegments} loading={segments.loading()} failed={segments.failed()}
              empty={!segments.total()} more={segments.more()} load={segments.load} />
          </li>
        </Show>
      </ul>
    </section>
  );
}

export function RouteCard(props: Omit<View, 'segments'> & { failed: (message: string) => void }) {
  const { catalog, route } = props;
  const id = createUniqueId();
  const frame = frameEvents();
  const segments = catalog.segmentsOf(route);
  const scroll = { top: 0 };
  const range = formatDashcamTimeRange(route.start, route.end);
  const [date, time] = [range.split(' ')[0], range.slice(range.indexOf(' ') + 1)];
  const title = routeTitle(route.route);
  const request = new AbortController();
  onCleanup(() => request.abort());
  const [expanded, setExpanded] = createSignal(false);
  const [interacted, setInteracted] = createSignal(false);
  const [near, setNear] = createSignal(false);
  const open = () => catalog.wide() ? near() : expanded();
  let card: HTMLElement | undefined;
  let stop: (() => void) | undefined;
  onSettled(() => {
    if (!card) return;
    // Keep rows that hold keyboard focus. Everything else away from the viewport is released.
    stop = props.frames.near(card, visible => setNear(visible || !!card?.contains(document.activeElement)));
  });
  onCleanup(() => stop?.());
  createEffect(open, value => { if (value) segments.start(); });

  const toggle = () => {
    setInteracted(true);
    setExpanded(!expanded());
    requestAnimationFrame(async () => {
      const body = card?.querySelector<HTMLElement>('.logs-card__body');
      if (!body || !expanded()) return;
      await Promise.allSettled(body.getAnimations().map(animation => animation.finished));
      if (!body.isConnected || !expanded()) return;
      const reduced = props.frames.reduced();
      body.querySelector('.logs-segment-list')?.scrollIntoView({ block: 'nearest', behavior: reduced ? 'instant' : 'smooth' });
    });
  };
  const all = async (open: (transfer: Transfer<SegmentSelection>) => void) => {
    const source = await segments.captureAll();
    if (request.signal.aborted) return;
    if (source) open({ source });
    else props.failed(props.t.segmentError);
  };
  const menu = () => {
    const items: ActionMenuItem[] = [];
    if (catalog.canPlay) items.push({ label: tripLabels[props.locale].title, onSelect: () => catalog.openTrip(route) });
    if (catalog.canUpload) items.push({
      label: uploadLabels[props.locale].send, separatorBefore: items.length > 0, onSelect: () => void all(catalog.openUpload),
    });
    if (catalog.canDownload) items.push({
      label: downloadLabels[props.locale].save, separatorBefore: items.length === 1 && !catalog.canUpload,
      onSelect: () => void all(catalog.openDownload),
    });
    if (route.start > 0) items.push({ label: downloadLabels[props.locale].byTime, onSelect: () => catalog.openByTime(route) });
    return items;
  };
  const selected = () => segments.selectedCount();
  const picture = () => (
    <Frame frames={props.frames} segment={route.cover} video={route.video} active={frame.active()} emptyLabel={props.t.noPreview} />
  );
  return (
    <li>
      <article ref={card} class="logs-card logs-card--dashcam" data-record={route.route} aria-label={range || title}
        data-interacted={interacted() ? 'true' : undefined} data-expanded={expanded() ? 'true' : 'false'}>
        <div class="logs-card__media logs-card__meta">
          <div class="logs-preview-wrap" {...frame.events}>
            <Show when={route.video && catalog.canPlay} fallback={
              <span class="logs-preview logs-preview--unavailable">
                {route.video ? picture() : props.t.noPlayable}
              </span>
            }>
              <a class="logs-preview" aria-haspopup="dialog" href={props.player.href(route.cover)}
                aria-label={[props.t.previewLabel, title, props.t.play].join(' · ')}>
                {picture()}
                <span class="logs-preview__play" aria-hidden="true"><IconPlay class="cw-icon" /></span>
              </a>
            </Show>
            <h2 class="logs-card__time cw-section-title">
              <Show when={range} fallback={<span class="logs-preview__range">{title}</span>}>
                <span class="logs-preview__date">{date}</span>{' '}
                <span class="logs-preview__range">{time}</span>
              </Show>
              <span class="logs-preview__count">{props.t.segments(route.count)}</span>
            </h2>
            <Show when={menu().length}>
              <ActionMenu class="logs-preview__menu" label={props.t.more} menuLabel={props.t.actions} items={menu()} />
            </Show>
          </div>
          <div class="logs-card__info">
            <span class="logs-card__title" title={route.route}>{title}</span>
            <span class="logs-card__duration">{duration(route)}</span>
            <button type="button" class="logs-card__toggle" aria-label={expanded() ? props.t.hide : props.t.show}
              aria-expanded={expanded() ? 'true' : 'false'} aria-controls={id} onClick={toggle}>
              <Show when={selected() > 0 && !expanded()} fallback={<span>{expanded() ? props.t.hide : props.t.show}</span>}>
                <span class="logs-card__toggle-count">{props.t.selected(selected())}</span>
              </Show>
              <IconChevronDown class="cw-icon cw-icon--sm" />
            </button>
          </div>
        </div>
        <div class="logs-card__body" id={id}>
          <Show when={open()} fallback={
            <Show when={catalog.wide()}>
              <div class="logs-card__segments device-logs__released" aria-hidden="true">
                <div class="logs-card__selection" />
                <div class="logs-segment-list" />
              </div>
            </Show>
          }>
            <SegmentList {...props} segments={segments} scroll={scroll} keepOpen={() => setExpanded(true)} />
          </Show>
        </div>
      </article>
    </li>
  );
}
