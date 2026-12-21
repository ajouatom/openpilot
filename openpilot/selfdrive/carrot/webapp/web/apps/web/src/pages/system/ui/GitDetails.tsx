import { For, Show, createEffect, createMemo, createSignal, createUniqueId, onSettled } from 'solid-js';
import { Button, SearchField, SelectField } from '@carrot/ui';
import { branchList, branchPreview, commitPageSize, gitLog, type updateSummary } from '@/entities/maintenance';
import { locale, t } from '@/shared/i18n';
import { SystemActionRow } from './SystemLinkRow';

export function ReleaseChanges(props: { result: ReturnType<typeof updateSummary> }) {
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
          <h3 class="system-row__title" id={id + '-title'}>{t('maintainChangesTitle', { count: props.result.commit_count })}</h3>
          <span class="cw-supporting-text">{props.result.before} → {props.result.after}</span>
        </div>
        <Show when={expandable()}>
          <Button size="sm" variant="ghost" aria-expanded={expanded()} aria-controls={id}
            onClick={() => setExpanded(value => !value)}>
            {t(expanded() ? 'maintainCollapse' : 'maintainExpand')}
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
              <Show when={expanded() && props.result.commit_count > 1}>
                <span class="maintenance-changes__hash">{commit.hash}</span>
              </Show>
            </li>
          )}</For>
        </ul>
      </div>
    </div>
  );
}

export function BranchChoices(props: { reset: boolean; busy: boolean; onChoose: (ref: string) => void }) {
  const repo = createMemo(branchList);
  const groups = createMemo(() => repo().remotes
    .filter(remote => !props.reset || remote === 'origin')
    .map(remote => ({
      remote,
      url: repo().remote_urls[remote],
      entries: repo().branch_items.filter(entry => entry.remote === remote),
    })));
  return (
    <For each={groups()}>{group => (
      <section class="system-action-group">
        <h3 class="cw-section-label">{group.remote} · {group.url}</h3>
        <ul class="system-card__list">
          <For each={group.entries}>{entry => {
            const current = () => entry.ref === repo().upstream;
            const tip = branchPreview(entry.name);
            return (
              <SystemActionRow title={entry.label} detail={t('maintainTip', { version: tip.version, hash: tip.hash })}
                status={current() ? t('maintainHere') : undefined} disabled={props.busy || (!props.reset && current())}
                onClick={() => props.onChoose(entry.ref)} />
            );
          }}</For>
        </ul>
      </section>
    )}</For>
  );
}

export function CommitHistory(props: { busy: boolean; onRestore: (hash: string) => void }) {
  const [query, setQuery] = createSignal('');
  const [date, setDate] = createSignal('');
  const [limit, setLimit] = createSignal(commitPageSize);
  const log = createMemo(gitLog);
  // Preserve the calendar date and wall time from Git's ISO timestamp.
  const entries = createMemo(() => log().commits.map(commit => ({
    ...commit, day: commit.committedAt?.slice(0, 10) ?? '',
  })));
  const days = createMemo(() => [...new Set(entries().map(row => row.day).filter(Boolean))].sort().reverse());
  const dateOptions = createMemo(() => [
    { value: '', label: t('maintainAllDates') },
    ...days().map(value => ({ value, label: value })),
  ]);
  const formatter = createMemo(() => new Intl.DateTimeFormat(locale(), { dateStyle: 'long', timeZone: 'UTC' }));
  const shortDate = createMemo(() => new Intl.DateTimeFormat(locale(), { month: 'short', day: 'numeric', timeZone: 'UTC' }));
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
          <SearchField value={query()} onInput={setQuery} placeholder={t('maintainHistorySearch')}
            ariaLabel={t('maintainHistorySearch')} clearLabel={t('clear')} />
          <Show when={days().length}>
            <SelectField label={t('maintainDate')} value={date()} options={dateOptions()} onChange={setDate} />
          </Show>
        </div>
        <p class="cw-supporting-text" role="status" tabindex="-1">{branchList().upstream} · {matches().length} / {entries().length}</p>
      </div>
      <ul class="system-card__list">
        <For each={visible()} fallback={<li class="cw-supporting-text">{t('paletteNoResults')}</li>}>
          {(commit, index) => (
            <li class="maintenance-commit">
              <Show when={visible()[index() - 1]?.day !== commit.day}>
                <h3 class="cw-section-label">{commit.day ? formatter().format(new Date(commit.day)) : t('maintainUndated')}</h3>
              </Show>
              <div class="maintenance-commit__row">
                <p>{commit.message}</p>
                <div class="cw-supporting-text">
                  <Show when={commit.committedAt}>{stamp =>
                    <time datetime={stamp()}>{date() ? '' : shortDate().format(new Date(commit.day)) + ' '}{stamp().slice(11, 16)} · </time>}
                  </Show>
                  <span>{commit.hash}</span>
                </div>
                <Show when={commit.hash !== log().current_commit}
                  fallback={<span class="cw-supporting-text">{t('maintainInstalled')}</span>}>
                  <Button variant="ghost" size="sm" disabled={props.busy} class="maintain-commit" aria-haspopup="dialog"
                    aria-label={t('maintainRollback') + ' · ' + commit.hash}
                    onClick={() => props.onRestore(commit.hash)}>{t('maintainRollback')}</Button>
                </Show>
              </div>
            </li>
          )}
        </For>
      </ul>
      <div ref={end}>
        <Show when={more() && !('IntersectionObserver' in window)}>
          <Button size="sm" onClick={loadMore}>{t('settingDepthSeeMore')}</Button>
        </Show>
      </div>
    </>
  );
}
