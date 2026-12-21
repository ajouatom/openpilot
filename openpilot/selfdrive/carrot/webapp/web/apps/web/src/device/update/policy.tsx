import { createEffect, createSignal, Show } from 'solid-js';
import { supportsFeature, type Capabilities, type GitPolicy, type paths } from '@carrot/protocol';
import { Button, SelectField, Spinner, Switch } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { policyLabels } from './policy-labels';

const path = '/api/v1/system/update/policy' satisfies keyof paths;
const modes = ['off', 'park', 'disengaged'] as const;
type Status = 'loading' | 'ready' | 'saving' | 'saved' | 'loadError' | 'saveError';

async function request(signal: AbortSignal, patch?: GitPolicy): Promise<GitPolicy> {
  const timeout = AbortSignal.timeout(6000);
  const response = await fetch(path, {
    mode: 'same-origin', credentials: 'omit', cache: 'no-store', redirect: 'error', referrerPolicy: 'no-referrer',
    signal: patch ? timeout : AbortSignal.any([signal, timeout]),
    ...(patch && { method: 'PATCH', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(patch) }),
  });
  if (!response.ok) throw new Error('Update policy request failed');
  const data: GitPolicy = await response.json();
  if (typeof data?.auto_update_git_pull !== 'boolean' || !modes.includes(data.auto_update_reboot)
    || Object.keys(data).length !== 2) throw new Error('Invalid update policy');
  if (patch && (data.auto_update_git_pull !== patch.auto_update_git_pull
    || data.auto_update_reboot !== patch.auto_update_reboot)) throw new Error('Update policy mismatch');
  return data;
}

// A returning visitor should see the outcome of an in-flight save, even after navigating away.
let pending: Promise<GitPolicy> | undefined;

export function UpdatePolicy(props: { locale: Locale; features: Capabilities | undefined }) {
  const t = () => policyLabels[props.locale];
  const supported = () => supportsFeature(props.features, 'update_policy');
  const writable = () => supportsFeature(props.features, 'save_update_policy');
  const [policy, setPolicy] = createSignal<GitPolicy>();
  const [status, setStatus] = createSignal<Status>('loading');
  const [attempt, setAttempt] = createSignal(0);
  const disabled = () => !writable() || status() === 'saving';
  let visit: AbortController | undefined;

  async function load(signal: AbortSignal) {
    try {
      if (pending) await pending.catch(() => undefined);
      signal.throwIfAborted();
      const data = await request(signal);
      signal.throwIfAborted();
      setPolicy(data);
      setStatus('ready');
    } catch {
      if (!signal.aborted) setStatus('loadError');
    }
  }

  createEffect(() => [props.features, attempt()], () => {
    setPolicy(undefined);
    setStatus('loading');
    if (!supported()) return;
    const controller = visit = new AbortController();
    void load(controller.signal);
    return () => controller.abort();
  });

  async function save(next: GitPolicy) {
    const signal = visit?.signal;
    if (pending || disabled() || !policy() || !signal || signal.aborted) return;
    setStatus('saving');
    try {
      pending = request(signal, next);
      const result = await pending;
      if (signal.aborted) return;
      setPolicy(result);
      setStatus('saved');
    } catch {
      if (signal.aborted) return;
      setPolicy(undefined);
      setStatus('saveError');
    } finally {
      pending = undefined;
    }
  }

  return (
    <Show when={supported()}>
      <section class="app-prefs-group device-update__policy" aria-labelledby="update-policy">
        <h2 class="cw-section-title" id="update-policy">{t().title}</h2>
        <Show when={policy()}>{data =>
          <ul class="system-list preference-list">
            <PreferenceRow label={t().pull} help={t().pullHelp}>
              <Switch label={t().pull} checked={data().auto_update_git_pull} disabled={disabled()}
                onChange={enabled => void save({ ...data(), auto_update_git_pull: enabled })} />
            </PreferenceRow>
            <PreferenceRow label={t().reboot} help={t().rebootHelp}>
              <SelectField label={t().reboot} value={data().auto_update_reboot} disabled={disabled()}
                options={modes.map(value => ({ value, label: t()[value] }))}
                onChange={value => {
                  const mode = modes.find(item => item === value);
                  if (mode) void save({ ...data(), auto_update_reboot: mode });
                }} />
            </PreferenceRow>
          </ul>
        }</Show>
        <Show when={status() === 'loadError' || status() === 'saveError'}>
          <div class="app-prefs-group__actions">
            <p role="alert">{status() === 'loadError' ? t().loadError : t().saveError}</p>
            <Button size="sm" class="device-update__policy-retry" onClick={() => setAttempt(n => n + 1)}>
              {t().retry}
            </Button>
          </div>
        </Show>
        <p class="cw-supporting-text" role="status">
          <Show when={status() === 'loading' || status() === 'saving'}>
            <Spinner size="sm" /> {status() === 'loading' ? t().loading : t().saving}
          </Show>
          <Show when={status() === 'saved'}>{t().saved}</Show>
          <Show when={status() === 'ready' && !writable()}>{t().readOnly}</Show>
        </p>
      </section>
    </Show>
  );
}
