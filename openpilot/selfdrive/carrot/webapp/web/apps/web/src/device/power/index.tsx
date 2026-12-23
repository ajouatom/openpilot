import { createUniqueId, For, onSettled, Show } from 'solid-js';
import type { Capabilities, PowerAction, PowerPreview, PowerReceipt } from '@carrot/protocol';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { labels, type Labels } from './labels';
import { countsItems, createPowerSource } from './source';

type Props = { locale: Locale; features: Capabilities | undefined };
type Group = { title?: 'power' | 'restore' | 'remove'; actions: PowerAction[] };
const groups: Group[] = [
  { title: 'power', actions: ['reboot', 'shutdown'] },
  { title: 'restore', actions: ['rebuild_all', 'reset_settings', 'reset_camera_calibration'] },
  { title: 'remove', actions: ['delete_videos', 'delete_logs'] },
];
const stock: Group[] = [{ actions: ['reset_calibration'] }];
const gpu: Group[] = [{ actions: ['compile_restart'] }];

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
        <span>{props.t.skipped} <strong data-power-skipped={props.data.skipped}>{format(props.data.skipped)}</strong></span>
      </p>
    </Show>
  );
}

function createPowerControls(props: Props & { disabled?: boolean }) {
  const t = () => labels[props.locale];
  const source = createPowerSource(() => props.features);
  const disabled = () => !source.supported() || props.disabled || source.outcome()?.state === 'pending';
  const description = createUniqueId();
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

  const Result = () => (
    <Show when={source.outcome()}>{outcome =>
      <div ref={result} role="status" class="app-prefs-group" tabindex={-1} data-power-state={outcome().state}>
        <p><strong>{t().actions[outcome().action][0]}</strong> · {t()[outcome().state]}</p>
        <Show when={outcome().receipt}>{data => <>
          <Show when={outcome().state === 'incomplete' && data().requested}><p>{t().requested}</p></Show>
          <Counts data={data()} t={t()} locale={props.locale} />
        </>}</Show>
      </div>
    }</Show>
  );
  const Confirmation = () => (
    <Show keyed when={source.action()}>{action =>
      <Dialog open title={t().actions[action][0]} describedBy={description} closeLabel={t().close}
        onClose={source.cancel} footer={<>
          <Button onClick={source.cancel}>{t().cancel}</Button>
          <Show when={source.preview()?.count}>
            <Button variant="danger" disabled={disabled()} onClick={confirm}>{t().actions[action][1]}</Button>
          </Show>
        </>}>
        <div class="app-prefs-group" id={description}>
          <p>{t().actions[action][2]}</p>
          <Show when={!countsItems(action)}><p>{t().disconnect}</p></Show>
          <Show when={countsItems(action) || action === 'reset_calibration' || action === 'reset_camera_calibration'}><strong>{t().irreversible}</strong></Show>
          <div role="status" class="app-prefs-group">
            <Show when={source.preview()} fallback={
              <p data-power-state={source.error() ?? 'checking'}>{t()[source.error() ?? 'checking']}</p>
            }>{data => <>
              <Counts data={data()} t={t()} locale={props.locale} />
              <Show when={!data().count}><p data-power-state="empty">{t().empty}</p></Show>
            </>}</Show>
          </div>
        </div>
      </Dialog>
    }</Show>
  );
  return { source, disabled, Result, Confirmation };
}

function Actions(props: Props & { groups: Group[]; disabled?: boolean }) {
  const t = () => labels[props.locale];
  const { source, disabled, Result, Confirmation } = createPowerControls(props);
  const resultGroup = () => {
    const action = source.outcome()?.action;
    return action && (props.groups.find(group => group.actions.includes(action)) ?? props.groups[0]);
  };
  return (
    <div class="app-prefs-sheet">
      <Show when={props.features && !source.supported()}>
        <p role="status" data-power-state="unsupported">{t().unsupported}</p>
      </Show>
      <For each={props.groups}>{group => {
        const heading = createUniqueId();
        return (
          <section class="app-prefs-group" aria-labelledby={group.title ? heading : undefined}>
            <Show when={group.title}>{key => <h2 class="cw-section-label" id={heading}>{t()[key()]}</h2>}</Show>
            <ul class="system-list preference-list">
              <For each={group.actions}>{action => {
                const title = () => t().actions[action][0];
                const verb = () => t().actions[action][1];
                return (
                  <PreferenceRow label={title()} help={t().actions[action][2]}>
                    <span data-power-action={action}>
                      <Button size="sm" aria-haspopup="dialog" disabled={disabled()}
                        aria-label={title() === verb() ? title() : verb() + ' · ' + title()}
                        onClick={() => void source.ask(action)}>{verb()}</Button>
                    </span>
                  </PreferenceRow>
                );
              }}</For>
            </ul>
            <Show when={resultGroup() === group}><Result /></Show>
          </section>
        );
      }}</For>
      <Confirmation />
    </div>
  );
}

export function VehicleReboot(props: Props) {
  const { source, Result, Confirmation } = createPowerControls(props);
  onSettled(() => { void source.ask('reboot'); });
  return <>
    <Show when={source.outcome()?.action === 'reboot'}><Result /></Show>
    <Confirmation />
  </>;
}

export function PowerView(props: Props) {
  return <Actions groups={groups} locale={props.locale} features={props.features} />;
}

export function StockCalibrationReset(props: Props & { disabled: boolean }) {
  return <Actions groups={stock} locale={props.locale} features={props.features} disabled={props.disabled} />;
}

export function CompileRestart(props: Props & { disabled: boolean }) {
  return <Actions groups={gpu} locale={props.locale} features={props.features} disabled={props.disabled} />;
}
