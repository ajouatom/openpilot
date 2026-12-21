import { createSignal, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ReleaseChanges } from '@/shared/ui/update';
import { Browse, type Panel } from './Browse';
import { labels } from './labels';
import { UpdatePolicy } from './policy';
import type { Selection, UpdateSource } from './source';
import './update.css';

const short = (hash: string) => hash.slice(0, 9);
const version = (...parts: (string | null | undefined)[]) => parts.filter(Boolean).join(' · ');

export function UpdateView(props: {
  source: UpdateSource; locale: Locale; features: Capabilities | undefined; advanced: boolean;
}) {
  const { report, busy, state, canCheck, canApply, retry, check, change } = props.source;
  const outcome = () => change()?.outcome;
  const t = () => labels[props.locale];
  const [panel, setPanel] = createSignal<Panel>();
  const [selection, setSelection] = createSignal<Selection>();
  let status: HTMLDivElement | undefined;
  const stamp = () => {
    const checked = report()?.checked_at;
    return checked == null ? t().cached : t().checked + ' · ' +
      new Date(checked * 1000).toLocaleString(props.locale, { dateStyle: 'medium', timeStyle: 'short' });
  };
  const installable = () => !props.advanced && canApply() && state() === 'available'
    && report()?.checked_at != null && report()?.branch && report()?.upstream && report()?.target;
  function choose(action: Selection['action'], target: string, name?: string) {
    const data = report();
    if (data && canApply() && !busy() && state() !== 'error') {
      setSelection({ action, target, head: data.head, branch: data.branch, name });
    }
  }
  function submit(change: Selection) {
    setSelection(undefined);
    setPanel(undefined);
    void props.source.apply(change);
    requestAnimationFrame(() => status?.focus());
  }
  return (
    <div class="device-update" data-state={state()} data-outcome={outcome()}>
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
              <div ref={status} class="system-row__copy" role="status" tabindex="-1" aria-atomic="true">
                <h2 class="cw-section-title" id="update-status">
                  {outcome() === 'applying' ? t().result.applying : busy() ? t().checking : t()[state()]}
                </h2>
                <Show when={outcome() !== 'applying' && outcome()}>{value =>
                  <p>{t().result[value()]}</p>
                }</Show>
                <Show when={change()?.installRecordFailed}><p>{t().installRecordFailed}</p></Show>
                <Show when={change()?.jobReceiptFailed}><p>{t().jobReceiptFailed}</p></Show>
                <p class="cw-supporting-text">{stamp()}</p>
              </div>
              <div class="device-update__actions">
                <Show when={canCheck() || state() === 'error'}>
                  <Button variant={installable() ? 'ghost' : 'primary'} size="sm" class="device-update__check"
                    disabled={busy()} onClick={canCheck() ? check : retry}>
                    <Show when={busy()}><Spinner size="sm" /></Show>
                    {data().checked_at != null || state() === 'error' ? t().recheck : t().check}
                  </Button>
                </Show>
                <Show when={installable()}>{target =>
                  <Button variant="primary" size="sm" class="device-update__install" disabled={busy()}
                    aria-haspopup="dialog" onClick={() => choose('install', target(), data().upstream ?? undefined)}>
                    {t().install}
                  </Button>
                }</Show>
              </div>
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
              <Show when={!props.advanced && state() !== 'error' && data().changes.length > 0 && data().target}>{target =>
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
          <Browse data={data()} locale={props.locale} source={props.source} advanced={props.advanced}
            panel={panel()} open={setPanel} choose={choose} />
          <Show keyed when={selection()}>{change =>
            <Dialog open class="device-update__confirm" title={t()[change.action]} closeLabel={t().close}
              describedBy="change-description" onClose={() => setSelection(undefined)}
              footer={
                <>
                  <Button class="device-update__cancel" onClick={() => setSelection(undefined)}>{t().cancel}</Button>
                  <Button class="device-update__submit" variant="primary" disabled={busy()}
                    onClick={() => submit(change)}>{t()[change.action]}</Button>
                </>
              }>
              <div id="change-description" class="system-row__copy">
                <p>{t().confirm[change.action]}</p>
                <p class="system-row__title" title={change.target}>{version(change.name, short(change.target))}</p>
                <p class="cw-supporting-text">{version(t().installed, change.branch, short(change.head))}</p>
              </div>
            </Dialog>
          }</Show>
        </>
      }</Show>
      <Show when={!props.advanced}><UpdatePolicy locale={props.locale} features={props.features} /></Show>
    </div>
  );
}
