import { createEffect, createUniqueId, For, Show } from 'solid-js';
import type { Capabilities, PowerAction, PowerPreview, PowerReceipt } from '@carrot/protocol';
import { Button, Dialog, IconChevronRight, ProgressBar, Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import '@/shared/ui/system-card';
import { ConfirmDialog } from '../confirm';
import { labels, type Labels } from './labels';
import { countsItems, createPowerSource } from './source';

type Props = { locale: Locale; features: Capabilities | undefined };
type Group = { title?: 'power' | 'restore' | 'remove'; actions: PowerAction[] };
const groups: Group[] = [
  { title: 'power', actions: ['reboot', 'shutdown'] },
  { title: 'restore', actions: ['rebuild_all', 'reset_settings', 'reset_camera_calibration'] },
  { title: 'remove', actions: ['delete_videos', 'delete_logs', 'uninstall'] },
];
export const powerActionCount = groups.reduce((count, group) => count + group.actions.length, 0);

function Counts(props: { data: PowerPreview | PowerReceipt; t: Labels; locale: Locale }) {
  const format = (value: number) => value.toLocaleString(props.locale);
  const applied = () => 'applied' in props.data ? props.data.applied : undefined;
  return (
    <Show when={countsItems(props.data.action)}>
      <p class="app-prefs-group__actions">
        <span>{props.t.count} <strong data-power-count={props.data.count}>{format(props.data.count)}</strong></span>
        <Show when={applied() !== undefined}>
          <span>{props.t.applied} <strong data-power-applied={applied()}>{format(applied()!)}</strong></span>
        </Show>
        <Show when={props.data.skipped}>
          <span>{props.t.skipped} <strong data-power-skipped={props.data.skipped}>{format(props.data.skipped)}</strong></span>
        </Show>
      </p>
    </Show>
  );
}

/** Neither of these destroys anything. */
const harmless = (action: PowerAction) => action === 'compile_restart' || action === 'restart_gpu';

/** Works while the car is driving, so the question says what ends. */
const disconnects = (action: PowerAction) => action === 'reboot' || action === 'shutdown';

function createPowerControls(props: Props & { disabled?: (action?: PowerAction) => boolean; subject?: string }) {
  const t = () => labels[props.locale];
  const source = createPowerSource(() => props.features);
  const disabled = (action = source.action()) =>
    !source.supported() || !!props.disabled?.(action) || source.outcome()?.state === 'pending';
  let result: HTMLDivElement | undefined;

  function confirm() {
    if (disabled()) return;
    source.confirm();
    requestAnimationFrame(() => {
      if (!result?.isConnected || document.querySelector('dialog[open]')) return;
      result.focus({ preventScroll: true });
      result.scrollIntoView({ block: 'nearest' });
    });
  }

  /** The task, how it went, and what follows from it. */
  const summary = () => {
    const outcome = source.outcome();
    if (!outcome) return '';
    const state = outcome.state === 'pending' ? t().running : outcome.state === 'complete' ? t().done : t()[outcome.state];
    return t().actions[outcome.action][0] + ' · ' + state;
  };
  const Result = () => (
    <Show when={source.outcome()}>{outcome =>
      <div ref={result} role="status" class="app-prefs-group" tabindex={-1} data-power-state={outcome().state}>
        <p class="cw-supporting-text">{summary()}</p>
        <Show when={outcome().state === 'pending'}><ProgressBar ariaLabel={t().actions[outcome().action][0]} /></Show>
        <Show when={outcome().receipt}>{data => <>
          <Show when={outcome().state === 'incomplete' && data().requested}><p>{t().requested}</p></Show>
          <Show when={outcome().state === 'incomplete'}><Counts data={data()} t={t()} locale={props.locale} /></Show>
          <Show when={data().requested && data().action === 'rebuild_all'}><p>{t().rebuild}</p></Show>
          <Show when={data().requested && data().action === 'reset_camera_calibration'}><p>{t().recalibrate}</p></Show>
        </>}</Show>
      </div>
    }</Show>
  );
  const Confirmation = () => (
    <Show keyed when={source.action()}>{action =>
      <ConfirmDialog title={t().actions[action][0]} lead={harmless(action) ? props.subject : undefined}
        variant={harmless(action) ? 'primary' : 'danger'}
        body={t().actions[action][2] + (disconnects(action) ? ' ' + t().disconnect : harmless(action) ? '' : ' ' + t().irreversible)}
        confirmLabel={t().actions[action][1]} cancelLabel={t().cancel} closeLabel={t().close}
        disabled={disabled() || !source.preview()?.count} onConfirm={confirm} onClose={source.cancel}>
        <div role="status" class="app-prefs-group power-check">
          <Show when={source.preview()} fallback={
            <Show when={source.error()}>{key => <p data-power-state={key()}>{t()[key()]}</p>}</Show>
          }>{data => <>
            <Counts data={data()} t={t()} locale={props.locale} />
            <Show when={!data().count}>
              <p data-power-state="empty">{action === 'restart_gpu' ? t().noGpu : t().empty}</p>
            </Show>
          </>}</Show>
        </div>
      </ConfirmDialog>
    }</Show>
  );
  return { source, disabled, summary, Result, Confirmation };
}

function Actions(props: Props & { groups: Group[] }) {
  const t = () => labels[props.locale];
  const { source, disabled, summary, Result, Confirmation } = createPowerControls(props);
  const toast = createToast();
  createEffect(() => source.outcome()?.state, (state, previous) => {
    if (previous === 'pending' && (state === 'complete' || state === 'requested')) toast.show(summary());
  });
  return (
    <div class="system-action-groups">
      <Show when={props.features && !source.supported()}>
        <p role="status" data-power-state="unsupported">{t().unsupported}</p>
      </Show>
      <Result />
      <For each={props.groups}>{group => {
        const heading = createUniqueId();
        return (
          <section class="system-action-group" aria-labelledby={group.title ? heading : undefined}>
            <Show when={group.title}>{key => <h2 class="cw-section-label" id={heading}>{t()[key()]}</h2>}</Show>
            <ul class="system-list">
              <For each={group.actions}>{action => {
                const title = () => t().actions[action][0];
                const verb = () => t().actions[action][1];
                return (
                  <li class="system-row system-row--action">
                    <span class="system-row__copy">
                      <strong class="system-row__title">{title()}</strong>
                      <span class="cw-supporting-text system-row__desc">{t().actions[action][2]}</span>
                    </span>
                    <span data-power-action={action}>
                      <Button size="sm" aria-haspopup="dialog" disabled={disabled()}
                        aria-label={title() === verb() ? title() : verb() + ' · ' + title()}
                        onClick={() => void source.ask(action)}>{verb()}</Button>
                    </span>
                  </li>
                );
              }}</For>
            </ul>
          </section>
        );
      }}</For>
      <Confirmation />
      <Toast message={toast.message()} />
    </div>
  );
}

/** The vehicle dialog asks in place instead of opening a second dialog on top. */
export function createReboot(props: Props) {
  const t = () => labels[props.locale];
  const source = createPowerSource(() => props.features);
  const state = () => source.outcome()?.state ?? source.error() ?? (source.preview() ? undefined : 'checking' as const);
  const Status = () => (
    <>
      <Show when={!source.outcome()}><p>{t().disconnect}</p></Show>
      <div role="status">
        <Show when={state()}>{key => <p data-power-state={key()}>{t()[key()]}</p>}</Show>
      </div>
    </>
  );
  return {
    supported: source.supported, Status, state,
    ask: () => void source.ask('reboot'),
    ready: () => Boolean(source.preview()?.count),
    settled: () => Boolean(source.outcome()),
    cancel: source.cancel, confirm: source.confirm,
  };
}

export function PowerView(props: Props) {
  return <Actions groups={groups} locale={props.locale} features={props.features} />;
}

/** The same actions as rows inside the stock device list. */
export function createStockPower(props: Props & { disabled: boolean }) {
  const t = () => labels[props.locale];
  const source = createPowerSource(() => props.features);
  const toast = createToast();
  const description = createUniqueId();
  const disabled = () => !source.supported() || props.disabled || source.outcome()?.state === 'pending';
  const title = (action: PowerAction) =>
    action === 'reboot' ? t().restart : action === 'uninstall' ? t().uninstall : t().actions[action][0];
  const destroys = (action: PowerAction) => action === 'reset_calibration' || action === 'uninstall';
  const problem = () => {
    const state = source.outcome()?.state;
    return state && state !== 'pending' && state !== 'requested' && state !== 'complete' ? state : undefined;
  };
  createEffect(() => {
    const outcome = source.outcome();
    return outcome?.state === 'requested' || outcome?.state === 'complete'
      ? t().sent.replace('{action}', title(outcome.action)) : undefined;
  }, message => { if (message) toast.show(message); });

  const Rows = (rows: { actions: PowerAction[] }) => (
    <For each={rows.actions}>{action =>
      <li data-power-action={action}>
        <button type="button" class="system-row system-row--button" aria-haspopup="dialog" disabled={disabled()}
          onClick={() => void source.ask(action)}>
          <span class="system-row__copy"><strong class="system-row__title">{title(action)}</strong></span>
          <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
        </button>
      </li>
    }</For>
  );
  const Status = () => (
    <>
      <Show when={props.features && !source.supported()}>
        <p class="cw-supporting-text" role="status" data-power-state="unsupported">{t().unsupported}</p>
      </Show>
      <Show when={problem()}>{state => <p class="cw-supporting-text" role="status" data-power-state={state()}>{t()[state()]}</p>}</Show>
      <Show keyed when={source.action()}>{action =>
        <Dialog open title={title(action)} describedBy={description} closeLabel={t().close} onClose={source.cancel}
          footer={<>
            <Button variant="secondary" onClick={source.cancel}>{t().cancel}</Button>
            <Button variant={destroys(action) ? 'danger' : 'primary'}
              disabled={disabled() || !source.preview()?.count} onClick={source.confirm}>{t().apply}</Button>
          </>}>
          <p id={description}>
            {destroys(action) ? t().actions[action][2] : t().run.replace('{action}', title(action))}
          </p>
          <Show when={disconnects(action)}><p>{t().disconnect}</p></Show>
          <Show when={source.error() ?? (source.preview()?.count === 0 ? 'empty' as const : undefined)}>{state =>
            <p role="alert" data-power-state={state()}>{t()[state()]}</p>
          }</Show>
        </Dialog>
      }</Show>
      <Toast message={toast.message()} />
    </>
  );
  return { Rows, Status };
}

export function GpuActions(props: Props & { subject: string; disabled: (action?: PowerAction) => boolean }) {
  const { source, disabled, Result, Confirmation } = createPowerControls(props);
  return <>
    <Show when={source.supported()}>
      <div class="system-actions">
        <For each={['compile_restart', 'restart_gpu'] as const}>{action =>
          <span data-power-action={action}>
            <Button aria-haspopup="dialog" disabled={disabled(action)}
              onClick={() => void source.ask(action)}>{labels[props.locale].actions[action][0]}</Button>
          </span>
        }</For>
      </div>
    </Show>
    <Result />
    <Confirmation />
  </>;
}
