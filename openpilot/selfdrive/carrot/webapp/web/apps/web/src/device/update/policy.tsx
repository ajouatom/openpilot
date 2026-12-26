import { createEffect, createSignal, Show } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type Capabilities, type GitOutcome, type GitPolicy, type GitPolicyPatch, type paths } from '@carrot/protocol';
import { Button, SelectField, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingRows } from '@/shared/ui/loading';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { labels } from './labels';
import { policyLabels } from './policy-labels';

const path = '/api/v1/system/update/policy' satisfies keyof paths;
const modes = ['off', 'park', 'disengaged'] as const;
type Status = 'loading' | 'ready' | 'saving' | 'conflict' | 'loadError' | 'saveError';

async function request(signal: AbortSignal, patch?: GitPolicyPatch): Promise<GitPolicy> {
  const timeoutMs = 6000;
  const data = patch ? await apiJson('patch', path, { body: patch, timeoutMs })
    : await apiJson('get', path, { signal, timeoutMs });
  if (typeof data?.auto_update_git_pull !== 'boolean' || !modes.includes(data.auto_update_reboot)
    || Object.keys(data).length !== 2) throw new Error('Invalid update policy');
  if (patch && ('auto_update_git_pull' in patch
    ? data.auto_update_git_pull !== patch.auto_update_git_pull.value
    : data.auto_update_reboot !== patch.auto_update_reboot.value)) throw new Error('Update policy mismatch');
  return data;
}

// A returning visitor should see the outcome of an in-flight save, even after navigating away.
let pending: Promise<GitPolicy> | undefined;

export function UpdatePolicy(props: { locale: Locale; features: Capabilities | undefined; blocked?: GitOutcome | null }) {
  const t = () => policyLabels[props.locale];
  const supported = () => supportsFeature(props.features, 'update_policy');
  const writable = () => supportsFeature(props.features, 'save_update_policy');
  const [policy, setPolicy] = createSignal<GitPolicy>();
  const [status, setStatus] = createSignal<Status>('loading');
  const [attempt, setAttempt] = createSignal(0);
  const waiting = () => {
    const reason = props.blocked;
    if (!reason) return;
    return t().waiting + ' · ' + (reason === 'dirty' || reason === 'diverged' ? t()[reason] : labels[props.locale].result[reason]);
  };
  const disabled = () => !writable() || status() === 'saving';
  let visit: AbortController | undefined;
  let section: HTMLElement | undefined;
  let control = '[role="switch"]';

  function restoreFocus(signal: AbortSignal) {
    requestAnimationFrame(() => {
      if (!signal.aborted && document.activeElement === document.body)
        section?.querySelector<HTMLElement>(control + ', .device-update__policy-retry')?.focus();
    });
  }

  async function load(signal: AbortSignal, outcome: 'ready' | 'conflict' = 'ready') {
    try {
      if (pending) await pending.catch(() => undefined);
      signal.throwIfAborted();
      const data = await request(signal);
      signal.throwIfAborted();
      setPolicy(data);
      setStatus(outcome);
    } catch {
      if (!signal.aborted) setStatus('loadError');
    }
  }

  createEffect(() => [props.features, attempt()], () => {
    setPolicy(undefined);
    setStatus('loading');
    if (!supported()) return;
    const controller = visit = new AbortController();
    const loaded = load(controller.signal);
    if (attempt()) void loaded.then(() => restoreFocus(controller.signal));
    return () => controller.abort();
  });

  async function save(next: GitPolicyPatch) {
    const signal = visit?.signal;
    if (pending || disabled() || !policy() || !signal || signal.aborted) return;
    control = 'auto_update_git_pull' in next ? '[role="switch"]' : '[role="combobox"]';
    setStatus('saving');
    try {
      pending = request(signal, next);
      const result = await pending;
      if (signal.aborted) return;
      setPolicy(result);
      setStatus('ready');
    } catch (error) {
      if (signal.aborted) return;
      setPolicy(undefined);
      if (error instanceof HttpError && error.status === 409) {
        setStatus('loading');
        await load(signal, 'conflict');
      } else setStatus('saveError');
    } finally {
      pending = undefined;
      restoreFocus(signal);
    }
  }

  return (
    <Show when={supported()}>
      <section ref={section} class="app-prefs-group device-update__policy" aria-label={t().title}>
        <Show when={policy()}>{data =>
          <ul class="system-list preference-list">
            <PreferenceRow label={t().pull} help={t().pullHelp}>
              <Switch label={t().pull} checked={data().auto_update_git_pull} disabled={disabled()}
                onChange={value => void save({ auto_update_git_pull: { expected: data().auto_update_git_pull, value } })} />
            </PreferenceRow>
            <PreferenceRow label={t().reboot}>
              <SelectField label={t().reboot} value={data().auto_update_reboot} disabled={disabled()}
                options={modes.map(value => ({ value, label: t()[value] }))}
                onChange={value => {
                  const mode = modes.find(item => item === value);
                  if (mode) void save({ auto_update_reboot: { expected: data().auto_update_reboot, value: mode } });
                }} />
            </PreferenceRow>
          </ul>
        }</Show>
        <Show when={policy()?.auto_update_git_pull && waiting()}>
          <p class="cw-supporting-text device-update__waiting">{waiting()}</p>
        </Show>
        <Show when={status() === 'loadError' || status() === 'saveError'}>
          <div class="app-prefs-group__actions">
            <p role="alert">{status() === 'loadError' ? t().loadError : t().saveError}</p>
            <Button size="sm" class="device-update__policy-retry" onClick={() => setAttempt(n => n + 1)}>
              {t().retry}
            </Button>
          </div>
        </Show>
        <Show when={status() === 'loading'}><LoadingRows label={t().loading} rows={2} /></Show>
        <p class="cw-supporting-text" role="status">
          <Show when={status() === 'conflict'}>{t().conflict}</Show>
          <Show when={status() === 'ready' && !writable()}>{t().readOnly}</Show>
        </p>
      </section>
    </Show>
  );
}
