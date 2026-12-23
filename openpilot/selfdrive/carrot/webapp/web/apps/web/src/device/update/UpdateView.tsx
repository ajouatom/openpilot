import { createSignal, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ReleaseChanges } from '@/shared/ui/update';
import { Browse, type Panel } from './Browse';
import { actionCopy, labels } from './labels';
import { UpdatePolicy } from './policy';
import { RemoteSettings } from './RemoteSettings';
import type { Selection, UpdateSource } from './source';
import { short, version, Versions, type SystemSource } from './Versions';
import './update.css';

export function UpdateView(props: {
  source: UpdateSource; systemSource: SystemSource; locale: Locale; features: Capabilities | undefined; advanced: boolean;
}) {
  const { report, busy, state, count, canCheck, canApply, retry, check, change } = props.source;
  const outcome = () => change()?.outcome;
  const current = () => state() === 'error' ? undefined : report();
  const t = () => labels[props.locale];
  const [panel, setPanel] = createSignal<Panel>();
  const [selection, setSelection] = createSignal<Selection>();
  let status: HTMLDivElement | undefined;
  const stamp = () => {
    const checked = report()?.checked_at;
    return checked == null ? t().cached : t().checked + ' · ' +
      new Date(checked * 1000).toLocaleString(props.locale, { dateStyle: 'medium', timeStyle: 'short' });
  };
  const installable = () => !props.advanced && canApply() && state() === 'available' && count() > 0
    && report()?.checked_at != null && report()?.branch && report()?.upstream && report()?.target;
  function choose(action: Selection['action'], target: string, name?: string) {
    const data = report();
    if (data && canApply() && !busy() && state() !== 'error') {
      setSelection({ action, target, head: data.head, branch: data.branch, name });
    }
  }
  const copy = (change: Selection) => actionCopy(t(), change.action, change.branch);
  function submit(change: Selection) {
    setSelection(undefined);
    setPanel(undefined);
    void props.source.apply(change);
    requestAnimationFrame(() => status?.focus());
  }
  return (
    <div class="device-update" data-state={state()} data-outcome={outcome()}>
      <section class="system-list" aria-labelledby="update-status">
        <div class="system-row device-update__summary">
          <div ref={status} class="system-row__copy" role="status" tabindex="-1" aria-atomic="true">
            <h2 class="cw-section-title" id="update-status">
              {outcome() === 'applying' ? t().result.applying : busy() && report() ? t().checking : t()[state()]}
            </h2>
            <Show when={outcome() !== 'applying' && outcome()}>{value =>
              <p>{t().result[value()]}</p>
            }</Show>
            <Show when={change()?.installRecordFailed}><p>{t().installRecordFailed}</p></Show>
            <Show when={change()?.jobReceiptFailed}><p>{t().jobReceiptFailed}</p></Show>
            <Show when={current()}>
              <p class="cw-supporting-text">
                <Show when={count() > 0}><span class="device-update__pending">{t().pending(count())}</span> · </Show>
                {stamp()}
              </p>
            </Show>
          </div>
          <div class="device-update__actions">
            <Show when={!report() && state() === 'error'}>
              <Button size="sm" class="device-update__retry" onClick={() => { status?.focus(); void retry(); }}>{t().retry}</Button>
            </Show>
            <Show when={report() && (canCheck() || state() === 'error')}>
              <Button variant={installable() ? 'ghost' : 'primary'} size="sm" class="device-update__check"
                disabled={busy()} onClick={canCheck() ? check : retry}>
                <Show when={busy()}><Spinner size="sm" /></Show>
                {report()?.checked_at != null || state() === 'error' ? t().recheck : t().check}
              </Button>
            </Show>
            <Show when={installable()}>{target =>
              <Button variant="primary" size="sm" class="device-update__install" disabled={busy()}
                aria-haspopup="dialog" onClick={() => choose('install', target(), report()?.upstream ?? undefined)}>
                {t().install}
              </Button>
            }</Show>
          </div>
          <Show when={state() !== 'unsupported'}>
            <Versions locale={props.locale} systemSource={props.systemSource} data={current()}
              build={props.features?.server_build_id} failed={state() === 'error'} />
          </Show>
          <Show when={current()}>{data =>
            <>
              <Show when={data().shallow}><p class="cw-supporting-text">{t().shallow}</p></Show>
              <Show when={!props.advanced && data().changes.length > 0 && data().target}>{target =>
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
            </>
          }</Show>
        </div>
      </section>
      <Show when={report()}>{data =>
        <>
          <Browse data={data()} locale={props.locale} source={props.source} advanced={props.advanced}
            panel={panel()} open={setPanel} choose={choose} />
          <Show keyed when={selection()}>{change =>
            <Dialog open class="device-update__confirm" title={copy(change).label} closeLabel={t().close}
              describedBy="change-description" onClose={() => setSelection(undefined)}
              footer={
                <>
                  <Button class="device-update__cancel" onClick={() => setSelection(undefined)}>{t().cancel}</Button>
                  <Button class="device-update__submit" variant="primary" disabled={busy() || !props.source.matchesReport(change)}
                    onClick={() => submit(change)}>{copy(change).label}</Button>
                </>
              }>
              <div id="change-description" class="system-row__copy">
                <p>{copy(change).prompt}</p>
                <p class="system-row__title" title={change.target}>{version(change.name, short(change.target))}</p>
                <p class="cw-supporting-text">{version(t().installed, change.branch, short(change.head))}</p>
                <Show when={!props.source.matchesReport(change)}><p role="alert">{t().result.conflict}</p></Show>
              </div>
            </Dialog>
          }</Show>
        </>
      }</Show>
      <Show when={!props.advanced}><UpdatePolicy locale={props.locale} features={props.features} /></Show>
      <Show when={props.advanced && props.source.canListRemotes()}>
        <RemoteSettings locale={props.locale} source={props.source} showBranches={() => setPanel('remoteBranches')} />
      </Show>
    </div>
  );
}
