import { For, Show, createEffect, createMemo, createSignal, createUniqueId, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { Button, SearchField, SelectField } from '@carrot/ui';
import './update.css';

interface Commit { message: string; hash: string; committedAt?: string | null }

export function ReleaseChanges(props: {
  result: { before: string; after: string; commits: readonly Commit[] };
  title: string; expand: string; collapse: string;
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
    </div>
  );
}

export function CommitHistory(props: {
  commits: readonly Commit[]; branch?: string; current: string; locale: string;
  labels: { allDates: string; search: string; clear: string; date: string; empty: string;
    undated: string; installed: string; more: string };
  pageSize?: number; action?: (hash: string) => JSX.Element;
}) {
  const [query, setQuery] = createSignal('');
  const [date, setDate] = createSignal('');
  const commitPageSize = props.pageSize ?? 20;
  const [limit, setLimit] = createSignal(commitPageSize);
  // Preserve the calendar date and wall time from Git's ISO timestamp.
  const entries = createMemo(() => props.commits.map(commit => ({
    ...commit, day: commit.committedAt?.slice(0, 10) ?? '',
  })));
  const days = createMemo(() => [...new Set(entries().map(row => row.day).filter(Boolean))].sort().reverse());
  const dateOptions = createMemo(() => [
    { value: '', label: props.labels.allDates },
    ...days().map(value => ({ value, label: value })),
  ]);
  const formatter = createMemo(() => new Intl.DateTimeFormat(props.locale, { dateStyle: 'long', timeZone: 'UTC' }));
  const shortDate = createMemo(() => new Intl.DateTimeFormat(props.locale, { month: 'short', day: 'numeric', timeZone: 'UTC' }));
  const matches = createMemo(() => {
    const terms = query().toLowerCase().split(/\s+/).filter(Boolean);
    return entries().filter(row => (!date() || row.day === date()) &&
      terms.every(term => row.hash.includes(term) || row.message.toLowerCase().includes(term) ||
        row.day.includes(term.replace(/[./]/g, '-'))));
  });
  const visible = createMemo(() => matches().slice(0, limit()));
  const more = () => limit() < matches().length;
  const loadMore = () => setLimit(n => n + commitPageSize);
  let end: HTMLDivElement | undefined;
  const body = () => end?.closest<HTMLElement>('.cw-dialog__body');
  createEffect(() => [query(), date()], () => {
    setLimit(commitPageSize);
    body()?.scrollTo({ top: 0, behavior: 'instant' });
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
          <SearchField autofocus={!props.action} value={query()} onInput={setQuery} placeholder={props.labels.search}
            ariaLabel={props.labels.search} clearLabel={props.labels.clear} />
          <Show when={days().length}>
            <SelectField label={props.labels.date} value={date()} options={dateOptions()} onChange={setDate} />
          </Show>
        </div>
        <p class="cw-supporting-text" role="status" tabindex="-1">{props.branch ? props.branch + ' · ' : ''}{matches().length} / {entries().length}</p>
      </div>
      <ul class={props.action ? 'system-card__list' : 'app-sheet-list'}>
        <For each={visible()} fallback={<li class="cw-supporting-text">{props.labels.empty}</li>}>
          {(commit, index) => (
            <li class="maintenance-commit">
              <Show when={visible()[index() - 1]?.day !== commit.day}>
                <h3 class="cw-section-label">{commit.day ? (props.action ? formatter().format(new Date(commit.day)) : commit.day) : props.labels.undated}</h3>
              </Show>
              <div class="maintenance-commit__row">
                <p>{commit.message}</p>
                <div class="cw-supporting-text">
                  <Show when={commit.committedAt}>{stamp =>
                    <time datetime={stamp()}>{date() || !props.action ? '' : shortDate().format(new Date(commit.day)) + ' '}{stamp().slice(11, 16)} · </time>}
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
        <Show when={more() && !('IntersectionObserver' in window)}>
          <Button size="sm" onClick={loadMore}>{props.labels.more}</Button>
        </Show>
      </div>
    </>
  );
}
