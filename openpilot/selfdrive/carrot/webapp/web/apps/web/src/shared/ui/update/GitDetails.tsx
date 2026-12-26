import { For, Show, createEffect, createMemo, createSignal, createUniqueId, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, SearchField, SelectField } from '@carrot/ui';
import './update.css';

interface Commit { message: string; hash: string; committedAt?: string | null }

interface HistoryPages {
  /** Days to offer, newest first. The search field finds any other date. */
  days: () => readonly string[];
  filter: () => void;
  status: () => string;
  loading: () => boolean;
  retry: () => string | undefined;
  more: () => boolean;
  load: () => void;
}

export function ReleaseChanges(props: {
  result: { before: string; after: string; commits: readonly Commit[] };
  title: string; expand: string; collapse: string;
  /** Shown when the list holds fewer commits than the title counts. */
  note?: string;
}) {
  const previewLines = 3;
  const id = createUniqueId();
  const [expanded, setExpanded] = createSignal(false);
  const [wraps, setWraps] = createSignal(false);
  const expandable = () => props.result.commits.length > previewLines || wraps();
  const entries = createMemo(() => expanded() ? props.result.commits : props.result.commits.slice(0, previewLines));
  let list!: HTMLUListElement;

  // A single translated message can exceed the preview even when the count is small.
  onSettled(() => {
    const observer = new ResizeObserver(() => {
      const line = parseFloat(getComputedStyle(list).lineHeight);
      const overflow = list.offsetHeight > line * previewLines + 1;
      setWraps(overflow);
      if (!overflow && props.result.commits.length <= previewLines) setExpanded(false);
    });
    observer.observe(list);
    return () => observer.disconnect();
  });

  return (
    <div class="maintenance-changes">
      <div class="maintenance-changes__head">
        <div class="maintenance-changes__meta">
          <h3 class="system-row__title" id={id + '-title'}>{props.title}</h3>
          <span class="cw-supporting-text">{props.result.before} → {props.result.after}</span>
        </div>
        <Show when={expandable()}>
          <Button size="sm" variant="ghost" aria-expanded={expanded()} aria-controls={id}
            onClick={() => setExpanded(value => !value)}>
            {expanded() ? props.collapse : props.expand}
          </Button>
        </Show>
      </div>
      <div id={id} class="maintenance-changes__body" role="region" aria-labelledby={id + '-title'}
        tabindex={expanded() && expandable() ? 0 : undefined}
        style={{ '--_preview-lines': String(previewLines) }} data-expanded={expanded() ? 'true' : undefined}>
        <ul ref={list}>
          <For each={entries()}>{commit => (
            <li>
              {commit.message}
              <Show when={expanded() && props.result.commits.length > 1}>
                <span class="maintenance-changes__hash">{commit.hash}</span>
              </Show>
            </li>
          )}</For>
        </ul>
      </div>
      <Show when={props.note}><p class="cw-supporting-text">{props.note}</p></Show>
    </div>
  );
}

export function CommitHistory(props: {
  commits: readonly Commit[]; branch?: string; current: string; locale: string;
  labels: { allDates: string; search: string; clear: string; date: string; empty: string;
    undated: string; installed: string; more: string };
  pageSize?: number; action?: (hash: string) => JSX.Element; pages?: HistoryPages;
  /** Optional in-memory view shared across mounts for the same checkout. */
  view?: { query: string; date: string; limit?: number; scrollTop: number };
}) {
  const [query, setQuery] = createSignal(() => props.view?.query ?? '');
  const [date, setDate] = createSignal(() => props.view?.date ?? '');
  const commitPageSize = props.pageSize ?? 20;
  const [limit, setLimit] = createSignal(() => props.view?.limit ?? commitPageSize);
  // Preserve the calendar date and wall time from Git's ISO timestamp.
  const day = (commit?: Commit) => commit?.committedAt?.slice(0, 10) ?? '';
  const days = createMemo(() => props.pages?.days() ?? [...new Set(props.commits.map(day).filter(Boolean))].sort().reverse());
  const dateOptions = createMemo(() => [
    { value: '', label: props.labels.allDates },
    ...days().map(value => ({ value, label: value })),
  ]);
  const formatter = createMemo(() => new Intl.DateTimeFormat(props.locale, { dateStyle: 'long', timeZone: 'UTC' }));
  const shortDate = createMemo(() => new Intl.DateTimeFormat(props.locale, { month: 'short', day: 'numeric', timeZone: 'UTC' }));
  const matches = createMemo(() => {
    const terms = query().toLowerCase().split(/\s+/).filter(Boolean);
    return props.commits.filter(row => (!date() || day(row) === date()) &&
      terms.every(term => row.hash.includes(term) || row.message.toLowerCase().includes(term) ||
        day(row).includes(term.replace(/[./]/g, '-'))));
  });
  const visible = createMemo(() => props.pages ? props.commits : matches().slice(0, limit()));
  const more = () => props.pages ? props.pages.more() && !props.pages.loading() && !props.pages.retry() : limit() < matches().length;
  function loadMore() {
    if (props.pages) return props.pages.load();
    const next = limit() + commitPageSize;
    if (props.view) props.view.limit = next;
    setLimit(next);
  }
  let end: HTMLDivElement | undefined;
  const body = () => end?.closest<HTMLElement>('.cw-dialog__body');
  function filter(text: string, selected: string) {
    setQuery(text);
    setDate(selected);
    setLimit(commitPageSize);
    if (props.view) Object.assign(props.view, { query: text, date: selected, limit: commitPageSize, scrollTop: 0 });
    props.pages?.filter();
    body()?.scrollTo({ top: 0, behavior: 'instant' });
  }
  onSettled(() => {
    const scroller = body();
    const view = props.view;
    if (!scroller || !view) return;
    scroller.scrollTop = view.scrollTop;
    // The native dialog can be detached before disposal, when scrollTop reads as zero.
    const remember = () => { view.scrollTop = scroller.scrollTop; };
    scroller.addEventListener('scroll', remember);
    return () => scroller.removeEventListener('scroll', remember);
  });
  createEffect(more, pending => {
    if (!pending || !end || !('IntersectionObserver' in window)) return;
    const observer = new IntersectionObserver(([entry]) => {
      if (entry?.isIntersecting && more()) loadMore();
    }, { root: body(), rootMargin: '0px 0px 25%' });
    observer.observe(end);
    return () => observer.disconnect();
  });

  return (
    <>
      <div class="maintenance-history__search">
        <div class="maintenance-history__fields">
          <SearchField autofocus={!props.action} value={query()} onInput={text => filter(text, date())}
            placeholder={props.labels.search}
            inputRef={input => { if (props.pages) input.maxLength = 128; }}
            ariaLabel={props.labels.search} clearLabel={props.labels.clear} />
          <Show when={props.pages || days().length}>
            <SelectField label={props.labels.date} value={date()} options={dateOptions()} onChange={value => filter(query(), value)} />
          </Show>
        </div>
        <p class="cw-supporting-text" role="status" tabindex="-1">{props.branch ? props.branch + ' · ' : ''}
          {props.pages ? props.pages.status() : matches().length + ' / ' + props.commits.length}</p>
      </div>
      <ul class={props.action ? 'system-card__list' : 'app-sheet-list'}>
        <For each={visible()} fallback={<Show when={!props.pages?.loading() && !props.pages?.retry()}>
          <li class="cw-supporting-text">{props.labels.empty}</li>
        </Show>}>
          {(commit, index) => (
            <li class="maintenance-commit">
              <Show when={!index() || day(visible()[index() - 1]) !== day(commit)}>
                <h3 class="cw-section-label">{day(commit) ? (props.action ? formatter().format(new Date(day(commit))) : day(commit)) : props.labels.undated}</h3>
              </Show>
              <div class="maintenance-commit__row">
                <p>{commit.message}</p>
                <div class="cw-supporting-text">
                  <Show when={commit.committedAt}>{stamp =>
                    <time datetime={stamp()}>{date() || !props.action ? '' : shortDate().format(new Date(day(commit))) + ' '}{stamp().slice(11, 16)} · </time>}
                  </Show>
                  <span title={commit.hash}>{commit.hash.slice(0, 9)}</span>
                </div>
                <Show when={commit.hash !== props.current}
                  fallback={<span class="cw-supporting-text">{props.labels.installed}</span>}>
                  {props.action?.(commit.hash)}
                </Show>
              </div>
            </li>
          )}
        </For>
      </ul>
      <div ref={end}>
        <Show when={props.pages?.retry()}>{label =>
          <Button size="sm" class="maintenance-history__retry" disabled={props.pages?.loading()}
            onClick={() => props.pages?.load()}>{label()}</Button>
        }</Show>
        <Show when={more() && !('IntersectionObserver' in window)}>
          <Button size="sm" class="maintenance-history__more" onClick={loadMore}>{props.labels.more}</Button>
        </Show>
      </div>
    </>
  );
}
