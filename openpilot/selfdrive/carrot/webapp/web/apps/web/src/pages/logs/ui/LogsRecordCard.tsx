import {
  For,
  Show,
  createSignal,
  createUniqueId,
} from 'solid-js';
import {
  ActionMenu,
  type ActionMenuItem,
  Button,
  Checkbox,
  Dialog,
  IconButton,
  IconInsights,
  IconChevronDown,
  IconCheck,
  IconClose,
  IconSend,
  IconDisplay,
  IconDownload,
  IconPlay,
} from '@carrot/ui';
import { DriveRoad } from '@/widgets/drive-workspace';
import { ConfirmActionDialog } from '@/features/confirm-action';
import {
  formatDashcamTimeRange,
  formatLogBytes,
  formatScreenDuration,
  formatClock,
  deleteRecording,
  recentSegment,
  newestSegmentFirst,
  type LogTransferRequest,
  routeTitle,
  type LogDashcamRecord,
  type LogFileInfo,
  type LogScreenRecord,
  type LogSegment,
} from '@/entities/logs';
import { formatNumber, t } from '@/shared/i18n';
import { LogSendDialog, transferMessage } from './LogSendDialog';
import { LogDownloadDialog } from './LogDownloadDialog';
import './logs-record-card.css';

function LogFrame(props: { src?: string; kind: 'preview' | 'segment' | 'screen' }) {
  const [failed, setFailed] = createSignal<string>();
  return (
    <Show
      when={props.src && props.src !== failed()}
      fallback={props.kind === 'screen'
        ? <IconDisplay class="cw-icon cw-icon--sm" />
        : <DriveRoad />}
    >
      <img class="logs-frame" src={props.src} alt="" loading="lazy" decoding="async"
        onError={(event) => setFailed(event.currentTarget.getAttribute('src') ?? undefined)} />
    </Show>
  );
}

export interface LogsDashcamCardProps {
  showToast: (message: string) => void;
  record: LogDashcamRecord;
  videoLink: (id: string) => string;
  onSummary: (route: string) => void;
  onPlay: (id: string, analysis?: boolean) => void;
}

export interface LogsScreenCardProps {
  onPlay: (id: string) => void;
  showToast: (message: string) => void;
  record: LogScreenRecord;
}

function LogsFileKv(props: { info?: LogFileInfo }) {
  const rows = () => [
    [t('logsFileLength'), props.info ? formatScreenDuration(props.info.durationSeconds) : '—'],
    [
      t('logsFileResolution'),
      props.info ? `${props.info.width} × ${props.info.height}` : '—',
    ],
    [t('logsFileFps'), props.info ? String(props.info.fps) : '—'],
    [t('logsFileFrames'), props.info ? String(props.info.frameCount) : '—'],
    [t('logsFileSize'), props.info ? formatLogBytes(props.info.sizeBytes) : '—'],
    [t('logsFileCodec'), props.info?.codec ?? '—'],
    [t('logsFileFormat'), props.info ? props.info.ext.toUpperCase() : '—'],
    [t('logsFileRecorded'), props.info?.startLabel ?? '—'],
  ];
  return (
    <dl class="logs-kv">
      <For each={rows()}>
        {([label, value]) => (
          <div class="logs-kv__row">
            <dt>{label}</dt>
            <dd>{value}</dd>
          </div>
        )}
      </For>
    </dl>
  );
}

/**
 * Dashcam route card: time-first media column with one
 * overflow menu and an inline segment list whose checkboxes stay on the left
 * while row click plays and secondary actions live in the row overflow menu.
 */
export function LogsDashcamCard(props: LogsDashcamCardProps) {
  const detailsId = createUniqueId();
  let cardRef: HTMLElement | undefined;
  let listRef: HTMLUListElement | undefined;
  const [expanded, setExpanded] = createSignal(false);
  const [interacted, setInteracted] = createSignal(false);
  const [selectedIds, setSelectedIds] = createSignal<ReadonlySet<string>>(
    new Set(),
  );
  const [sendOpen, setSendOpen] = createSignal(false);
  const [sendFolders, setSendFolders] = createSignal<readonly string[]>([]);
  const [sendFromSelection, setSendFromSelection] = createSignal(false);
  const [download, setDownload] = createSignal<{
    segments: readonly LogSegment[]; single: boolean; selected: boolean;
  } | null>(null);

  const titleText = () => routeTitle(props.record.route);
  const recordedRange = () =>
    formatDashcamTimeRange(props.record.routeStartEpoch, props.record.routeEndEpoch);
  const firstClip = () => props.record.segments[0];
  const playPreview = (event: MouseEvent) => {
    if (event.defaultPrevented || event.button !== 0 || event.metaKey ||
      event.ctrlKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    props.onPlay(firstClip().videoId);
  };
  const segmentCount = () => props.record.segments.length;
  const selectedCount = () => selectedIds().size;
  const allSelected = () => segmentCount() > 0 && selectedCount() === segmentCount();

  const onListKeyDown = (event: KeyboardEvent) => {
    if (!listRef || event.defaultPrevented || event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;
    if (event.key !== 'Home' && event.key !== 'End') return;
    const target = event.target;
    if (!(target instanceof HTMLElement) || target.closest('[role="menu"]')) return;
    const row = event.key === 'Home' ? listRef.firstElementChild : listRef.lastElementChild;
    if (!row) return;
    // Preserve the control column when jumping within a long trip.
    const column = target.matches('button[aria-haspopup="menu"]')
      ? 'button[aria-haspopup="menu"]'
      : target.matches('.logs-segment-play') ? '.logs-segment-play:enabled' : 'input';
    const control = row.querySelector<HTMLElement>(column) ?? row.querySelector('input');
    if (!control) return;
    event.preventDefault();
    control.focus({ preventScroll: true });
    row.scrollIntoView({ block: 'nearest' });
  };

  const focusFirstCheckbox = () => {
    window.setTimeout(() => {
      // Do not move the list back to row one after a bulk action.
      const target = listRef?.scrollTop
        ? cardRef?.querySelector<HTMLInputElement>('.logs-selection__all input')
        : listRef?.querySelector<HTMLInputElement>('input[type="checkbox"]');
      target?.focus({ preventScroll: true });
    }, 0);
  };

  const toggleSegment = (segmentId: string, checked: boolean) => {
    // Keep the active list available if the viewport narrows during a bulk action.
    if (checked) setExpanded(true);
    setSelectedIds((previous) => {
      const next = new Set(previous);
      if (checked) next.add(segmentId);
      else next.delete(segmentId);
      return next;
    });
  };

  const clearSelection = (restoreFocus = false) => {
    setSelectedIds(new Set<string>());
    setSendFromSelection(false);
    if (restoreFocus) focusFirstCheckbox();
  };

  const toggleAll = () => {
    if (allSelected()) {
      clearSelection(true);
    } else {
      setExpanded(true);
      setSelectedIds(new Set(props.record.segments.map((segment) => segment.folder)));
    }
  };

  const toggleExpanded = () => {
    setInteracted(true);
    setExpanded((value) => !value);
    if (!expanded()) return;
    // Reveal the list below the toolbar without resetting its own scroll offset.
    requestAnimationFrame(async () => {
      const body = cardRef?.querySelector<HTMLElement>('.logs-card__body');
      if (!body || !expanded()) return;
      await Promise.allSettled(body.getAnimations().map((animation) => animation.finished));
      if (!body.isConnected || !expanded()) return;
      const reduced = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
      listRef?.scrollIntoView({
        block: 'nearest', behavior: reduced ? 'instant' : 'smooth',
      });
    });
  };

  const openSend = (folders: readonly string[], fromSelection = false) => {
    if (!folders.length) return;
    setSendFolders(folders);
    setSendFromSelection(fromSelection);
    setSendOpen(true);
  };

  const openSendAll = () => openSend(props.record.segments.map(({ folder }) => folder));
  const openSendSelected = () => openSend([...selectedIds()], true);

  const sendLogs = (request: LogTransferRequest) => {
    const fromSelection = sendFromSelection();
    setSendOpen(false);
    props.showToast(transferMessage(request));
    if (fromSelection) clearSelection(true);
  };

  const downloadSelected = () => {
    if (selectedCount() === 0) return;
    setDownload({
      segments: props.record.segments.filter((item) => selectedIds().has(item.folder)),
      selected: true, single: false,
    });
  };

  const playSegment = (segment: LogSegment) => props.onPlay(segment.videoId);

  const openSummary = () => props.onSummary(props.record.route);
  const previewMenuItems = (): readonly ActionMenuItem[] => [
    { label: t('driveInsightsSummary'), onSelect: openSummary },
    { label: t('logsSend'), separatorBefore: true, onSelect: openSendAll },
    {
      label: t('logsDownload'),
      onSelect: () => setDownload({ segments: props.record.segments, selected: false, single: false }),
    },
  ];

  const segmentMenuItems = (segment: LogSegment): readonly ActionMenuItem[] => [
    ...(segment.videoUrl ? [{ label: t('logsSegmentPlay'), onSelect: () => playSegment(segment) }] : []),
    ...(segment.replaySegmentId ? [{
      label: t('driveReplayInsights'), onSelect: () => props.onPlay(segment.videoId, true),
    }] : []),
    {
      label: t('logsSend'),
      separatorBefore: true,
      onSelect: () => openSend([segment.folder]),
    },
    {
      label: t('logsSegmentDownload'),
      onSelect: () => setDownload({ segments: [segment], selected: false, single: true }),
    },
  ];

  return (
    <article
      aria-label={recordedRange() || titleText()}
      ref={cardRef}
      class="logs-card logs-card--dashcam"
      data-record={props.record.id}
      data-interacted={interacted() ? 'true' : undefined}
      data-expanded={expanded() ? 'true' : 'false'}
    >
      <div class="logs-card__media logs-card__meta">
        <div class="logs-preview-wrap">
          <Show
            when={firstClip()?.videoUrl}
            fallback={<span class="logs-preview logs-preview--unavailable">{t('logsVideoUnavailable')}</span>}
          >
            <a
              class="logs-preview"
              href={'#' + props.videoLink(firstClip().videoId)}
              aria-haspopup="dialog"
              data-managed-navigation=""
              onClick={playPreview}
              aria-label={`${t('logsPreviewDashcam')} · ${titleText()} · ${t('logsSegmentPlay')}`}
            >
              <LogFrame kind="preview" src={props.record.previewUrl ?? props.record.segments[0]?.thumbnailUrl} />
              <span class="logs-preview__play" aria-hidden="true">
                <IconPlay class="cw-icon" />
              </span>
            </a>
          </Show>
          <h2 class="logs-card__time cw-section-title">
            <Show when={recordedRange()} fallback={<span class="logs-preview__range">{titleText()}</span>}>
              {(range) => (
                <>
                  <span class="logs-preview__date">{range().split(' ')[0]}</span>{' '}
                  <span class="logs-preview__range">{range().slice(range().indexOf(' ') + 1)}</span>
                </>
              )}
            </Show>
            <span class="logs-preview__count">{t('logsSegmentCount', { count: segmentCount() })}</span>
          </h2>
          <ActionMenu
            label={t('logsMoreActions')}
            menuLabel={t('logsActionMenuLabel')}
            class="logs-preview__menu"
            items={previewMenuItems()}
          />
        </div>
        <div class="logs-card__info">
          <span class="logs-card__title">{titleText()}</span>
          <span class="logs-card__duration">
            {formatScreenDuration(props.record.routeEndEpoch - props.record.routeStartEpoch)}
          </span>
          <button
            type="button"
            class="logs-card__toggle"
            aria-label={expanded() ? t('logsHideSegments') : t('logsShowSegments')}
            aria-expanded={expanded() ? 'true' : 'false'}
            aria-controls={detailsId}
            onClick={toggleExpanded}
          >
            <Show
              when={selectedCount() > 0 && !expanded()}
              fallback={<span>{t(expanded() ? 'logsHideSegments' : 'logsShowSegments')}</span>}
            >
              <span class="logs-card__toggle-count">{t('logsSelectedCount', { count: selectedCount() })}</span>
            </Show>
            <IconChevronDown class="cw-icon cw-icon--sm" />
          </button>
        </div>
      </div>

      <div class="logs-card__body" id={detailsId}>
        <section
          class="logs-card__segments"
          aria-label={t('logsSegmentsTitle', { count: segmentCount() })}
        >
          <div class="logs-card__selection" role="group" aria-label={t('logsSegmentsTitle', { count: segmentCount() })}>
            <Checkbox
              class="logs-selection__all"
              checked={allSelected()}
              indeterminate={selectedCount() > 0 && !allSelected()}
              disabled={segmentCount() === 0}
              label={allSelected() ? t('logsDeselectAll') : t('logsSelectAll')}
              onChange={toggleAll}
            />
            <span class="logs-selection__summary">
              <span class="logs-selection__count" aria-live="polite" aria-atomic="true">
                {t('logsSelectedCount', { count: selectedCount() })}
              </span>
              <span class="logs-selection__fraction" aria-hidden="true">
                {formatNumber(selectedCount())} / {formatNumber(segmentCount())}
              </span>
            </span>
            <IconButton class="logs-selection__trip" size="sm" label={t('driveInsightsSummary')}
              aria-haspopup="dialog" onClick={openSummary}>
              <IconInsights class="cw-icon" />
            </IconButton>
            <Button size="sm" variant="ghost" class="logs-selection__send"
              aria-label={t('logsSendSelected')} title={t('logsSendSelected')}
              disabled={!selectedCount()} onClick={openSendSelected}>
              <IconSend class="cw-icon--sm" /><span>{t('logsSend')}</span>
            </Button>
            <Button size="sm" variant="ghost" class="logs-selection__download"
              aria-label={t('logsDownloadSelected')} title={t('logsDownloadSelected')}
              disabled={!selectedCount()} onClick={downloadSelected}>
              <IconDownload class="cw-icon--sm" /><span>{t('logsDownload')}</span>
            </Button>
            <Button size="sm" variant="ghost" class="logs-selection__cancel"
              aria-label={t('logsClearSelection')} title={t('logsClearSelection')}
              disabled={!selectedCount()} onClick={() => clearSelection(true)}>
              <IconClose class="cw-icon--sm" />
            </Button>
          </div>
          <ul ref={listRef} class="logs-segment-list" onKeyDown={onListKeyDown}>
            <For each={newestSegmentFirst() ? [...props.record.segments].reverse() : props.record.segments}>
              {(segment) => {
                const segmentLabel = () => t('logsSegmentIndex', { index: formatNumber(segment.index + 1) });
                const clock = formatClock(segment.startEpoch);
                const timeLabel = () => clock || segmentLabel();
                const duration = () => segment.endEpoch - segment.startEpoch;
                const details = () => [
                  clock && segmentLabel(),
                  duration() > 0 && formatScreenDuration(duration()),
                ].filter(Boolean).join(' · ');
                return (
                  <li
                    class="logs-segment-tile"
                    data-segment={segment.folder}
                    data-recent={recentSegment() === segment.folder ? 'true' : undefined}
                    data-selected={selectedIds().has(segment.folder) ? 'true' : undefined}
                  >
                    <Checkbox
                      checked={selectedIds().has(segment.folder)}
                      onChange={(checked) => toggleSegment(segment.folder, checked)}
                      ariaLabel={t('logsSelectSegmentAria', { time: timeLabel() })}
                    />
                    <button
                      type="button"
                      class="logs-segment-tile__main logs-segment-play"
                      disabled={!segment.videoUrl}
                      aria-haspopup="dialog"
                      onClick={() => playSegment(segment)}
                    >
                      <span class="logs-segment-tile__thumb" aria-hidden="true">
                        <LogFrame kind="segment" src={segment.thumbnailUrl} />
                        <IconPlay class="cw-icon cw-icon--sm" />
                      </span>
                      <span class="logs-segment-tile__copy">
                        <strong class="cw-section-label logs-segment-tile__title">{timeLabel()}</strong>
                        <Show when={recentSegment() === segment.folder}>
                          <span class="logs-recent" role="img" aria-label={t('logsRecentlyPlayed')} title={t('logsRecentlyPlayed')}>
                            <IconCheck class="cw-icon--sm" />
                          </span>
                        </Show>
                        <span class="logs-segment-tile__meta" title={segment.folder}>{details()}</span>
                      </span>
                      <span class="logs-segment-tile__action-label">
                        {t(segment.videoUrl ? 'logsSegmentPlay' : 'logsVideoUnavailable')}
                      </span>
                    </button>
                    <ActionMenu
                      label={t('logsSegmentActionsAria', { time: timeLabel() })}
                      menuLabel={t('logsActionMenuLabel')}
                      class="logs-segment-tile__menu"
                      items={segmentMenuItems(segment)}
                    />
                  </li>
                );
              }}
            </For>
          </ul>
        </section>
      </div>

      <LogDownloadDialog
        selection={download()}
        onClose={() => setDownload(null)}
        onSaved={() => {
          if (download()?.selected) clearSelection(true);
          setDownload(null);
        }}
      />
      <LogSendDialog
        open={sendOpen()}
        segments={sendFolders()}
        onClose={() => setSendOpen(false)}
        onSend={sendLogs}
      />
    </article>
  );
}

/** Recording previews open the player. Secondary file actions stay in the menu. */
export function LogsScreenCard(props: LogsScreenCardProps) {
  const titleId = createUniqueId();
  const [deleteOpen, setDeleteOpen] = createSignal(false);
  const [infoOpen, setInfoOpen] = createSignal(false);
  const titleText = () => props.record.name;
  let card!: HTMLElement;

  const confirmDelete = () => {
    const row = card.parentElement;
    const sibling = row?.nextElementSibling ?? row?.previousElementSibling;
    const focus = sibling?.querySelector<HTMLButtonElement>('.cw-action-menu__trigger')
      ?? document.querySelector<HTMLButtonElement>('.logs-tools button');
    setDeleteOpen(false);
    deleteRecording(props.record.id);
    props.showToast(t('logsRemoved'));
    requestAnimationFrame(() => focus?.focus());
  };

  const screenMenuItems = (): readonly ActionMenuItem[] => [
    {
      label: t('logsFileInfoTitle'),
      onSelect: () => setInfoOpen(true),
    },
    {
      label: t('logsDelete'),
      tone: 'danger',
      separatorBefore: true,
      onSelect: () => setDeleteOpen(true),
    },
  ];

  return (
    <article ref={card} aria-labelledby={titleId} class="logs-card logs-card--screen" data-record={props.record.id}>
      <div class="logs-screen-card__row">
        <button
          type="button"
          class="logs-screen-card__thumb"
          aria-label={[
            t('logsPlayRecording', { name: titleText() }),
            props.record.fileInfo && formatScreenDuration(props.record.fileInfo.durationSeconds),
          ].filter(Boolean).join(' · ')}
          aria-haspopup="dialog"
          onClick={() => props.onPlay(props.record.id)}
        >
          <span class="logs-screen-card__image" aria-hidden="true">
            <LogFrame kind="screen" src={props.record.thumbnailUrl} />
            <span class="logs-screen-card__play"><IconPlay class="cw-icon" /></span>
            <Show when={props.record.fileInfo}>
              {(info) => <span class="logs-screen-card__duration">{formatScreenDuration(info().durationSeconds)}</span>}
            </Show>
          </span>
        </button>
        <div class="logs-card__meta">
          <h2 id={titleId} class="cw-section-title logs-card__time">
            {props.record.startLabel || titleText()}
          </h2>
          <p class="cw-supporting-text logs-card__details">
            <Show when={props.record.startLabel}>
              <span class="logs-card__title">{titleText()}</span>
            </Show>
            <span>{formatLogBytes(props.record.sizeBytes)} · {props.record.ext.toUpperCase()}</span>
          </p>
        </div>
        <div class="logs-card__actions logs-screen-card__actions">
          <a
            class="cw-btn cw-btn--secondary cw-btn--sm logs-screen-card__download"
            href={props.record.videoUrl}
            download={titleText()}
            title={t('logsDownload')}
            aria-label={t('logsDownloadFile', { name: titleText() })}
          >
            <IconDownload class="cw-icon cw-icon--sm" />
            <span>{t('logsDownload')}</span>
          </a>
          <ActionMenu
            label={t('logsMoreActions')}
            menuLabel={t('logsActionMenuLabel')}
            class="logs-screen-card__menu"
            items={screenMenuItems()}
          />
        </div>
      </div>

      <Dialog
        open={infoOpen()}
        title={t('logsFileInfoTitle')}
        closeLabel={t('close')}
        onClose={() => setInfoOpen(false)}
        class="logs-file-dialog"
        footer={
          <Button variant="secondary" onClick={() => setInfoOpen(false)}>
            {t('close')}
          </Button>
        }
      >
        <div class="logs-file-dialog__body">
          <p class="logs-file-dialog__name">{titleText()}</p>
          <LogsFileKv info={props.record.fileInfo} />
        </div>
      </Dialog>

      <ConfirmActionDialog
        open={deleteOpen()}
        title={t('logsDeleteTitle')}
        body={t('logsRemoveCopy', { name: titleText() })}
        confirmLabel={t('logsDelete')}
        cancelLabel={t('cancel')}
        onConfirm={confirmDelete}
        onClose={() => setDeleteOpen(false)}
      />
    </article>
  );
}
