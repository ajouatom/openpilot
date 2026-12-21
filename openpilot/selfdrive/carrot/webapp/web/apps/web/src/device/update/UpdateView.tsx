import { createMemo, createSignal, For, Show } from 'solid-js';
import { Button, Dialog, IconChevronRight, Spinner } from '@carrot/ui';
import type { UpdateReport } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { CommitHistory, ReleaseChanges } from '@/shared/ui/update';
import { labels } from './labels';
import type { UpdateSource } from './source';
import './update.css';

const short = (hash: string) => hash.slice(0, 9);
const version = (...parts: (string | null | undefined)[]) => parts.filter(Boolean).join(' · ');

function Browse(props: { data: UpdateReport; locale: Locale }) {
  const t = () => labels[props.locale];
  const [panel, setPanel] = createSignal<'branches' | 'history'>();
  const commits = createMemo(() => props.data.history.map(item => ({ ...item, committedAt: item.committed_at })));
  return (
    <>
      <ul class="system-list">
        <For each={['branches', 'history'] as const}>{key =>
          <li>
            <button type="button" class={'system-row system-row--button device-update__' + key}
              aria-haspopup="dialog" onClick={() => setPanel(key)}>
              <span class="system-row__copy"><span class="system-row__title">{t()[key]}</span></span>
              <IconChevronRight class="cw-icon cw-icon--sm system-row__chevron" aria-hidden="true" />
            </button>
          </li>
        }</For>
      </ul>
      <Show when={panel()}>{open =>
        <Dialog open wide={open() === 'history'} focusableBody class={'maintenance-git--' + open()}
          title={t()[open()]} closeLabel={t().close} onClose={() => setPanel(undefined)}>
          <Show when={open() === 'branches'} fallback={
            <CommitHistory commits={commits()} current={props.data.head} locale={props.locale}
              branch={props.data.branch ?? short(props.data.head)} labels={t()} />
          }>
            <ul class="app-sheet-list">
              <For each={props.data.branches} fallback={<li class="cw-supporting-text">{t().noBranches}</li>}>{branch =>
                <li class="device-update__branch">
                  <span class="system-row__title">{branch.name}</span>
                  <span class="cw-supporting-text" title={branch.hash}>
                    {version(branch.name === props.data.upstream ? t().upstream : null, short(branch.hash))}
                  </span>
                </li>
              }</For>
            </ul>
          </Show>
        </Dialog>
      }</Show>
    </>
  );
}

export function UpdateView(props: { source: UpdateSource; locale: Locale }) {
  const { report, busy, state, canCheck, retry, check } = props.source;
  const t = () => labels[props.locale];
  const stamp = () => {
    const checked = report()?.checked_at;
    return checked == null ? t().cached : t().checked + ' · ' +
      new Date(checked * 1000).toLocaleString(props.locale, { dateStyle: 'medium', timeStyle: 'short' });
  };
  return (
    <div class="device-update" data-state={state()}>
      <Show when={report()} fallback={
        <div class="app-prefs-group__actions">
          <p class="cw-supporting-text" role="status">
            <Show when={busy()}><Spinner size="sm" /> </Show>{t()[state()]}
          </p>
          <Show when={state() === 'error'}>
            <Button size="sm" class="device-update__retry" onClick={retry}>{t().retry}</Button>
          </Show>
        </div>
      }>{data =>
        <>
          <section class="system-list" aria-labelledby="update-status">
            <div class="system-row device-update__summary">
              <div class="system-row__copy" role="status" aria-atomic="true">
                <h2 class="cw-section-title" id="update-status">{busy() ? t().checking : t()[state()]}</h2>
                <p class="cw-supporting-text">{stamp()}</p>
              </div>
              <Show when={canCheck()}>
                <Button variant="primary" size="sm" class="device-update__check" disabled={busy()} onClick={check}>
                  <Show when={busy()}><Spinner size="sm" /></Show>
                  {data().checked_at != null || state() === 'error' ? t().recheck : t().check}
                </Button>
              </Show>
              <dl class="device-update__versions">
                <dt>{t().installed}</dt>
                <dd title={data().head}>{version(data().version, data().branch, short(data().head))}</dd>
                <Show when={data().upstream || data().target}>
                  <dt>{t().remote}</dt>
                  <dd title={data().target ?? undefined}>
                    {version(data().target_version, data().upstream, short(data().target ?? ''))}
                  </dd>
                </Show>
              </dl>
              <Show when={data().shallow}><p class="cw-supporting-text">{t().shallow}</p></Show>
              <Show when={state() !== 'error' && data().changes.length > 0 && data().target}>{target =>
                <>
                  <ReleaseChanges title={t().changes(data().pending_count ?? data().changes.length)}
                    expand={t().expand} collapse={t().collapse}
                    result={{ before: short(data().head), after: short(target()),
                      commits: data().changes.map(item => ({ ...item, hash: short(item.hash) })) }} />
                  <Show when={(data().pending_count ?? 0) > data().changes.length}>
                    <p class="cw-supporting-text">{t().preview(data().changes.length)}</p>
                  </Show>
                </>
              }</Show>
            </div>
          </section>
          <Browse data={data()} locale={props.locale} />
        </>
      }</Show>
    </div>
  );
}
