import { createEffect, createSignal, createUniqueId, For, Show } from 'solid-js';
import { HttpError } from '@carrot/protocol';
import { Button, Checkbox, SelectField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import { joined } from './describe';
import { JobStatus } from './JobStatus';
import { labels } from './labels';
import { remoteLabels } from './remote-labels';
import { repositoryName, validName, validUrl } from './remotes';
import type { UpdateSource } from './source';

type Notice = 'loading' | 'loadError' | 'conflict' | 'unknown' | 'invalid';
const other = 'other';

/** Choose the repository to follow, or add it as a second remote. */
export function RemoteSettings(props: {
  locale: Locale; source: UpdateSource; tracked?: string; saved: (message: string) => void;
}) {
  const t = () => remoteLabels[props.locale];
  const common = () => labels[props.locale];
  const { remotes, canSaveRemote: writable, busy } = props.source;
  const [notice, setNotice] = createSignal<Notice | undefined>(remotes() ? undefined : 'loading');
  const [saving, setSaving] = createSignal(false);
  const [confirm, setConfirm] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  const [choice, setChoice] = createSignal<string>();
  const [add, setAdd] = createSignal(false);
  const [typedName, setTypedName] = createSignal<string>();
  const [typedUrl, setTypedUrl] = createSignal('');
  // The list of the page behind stays readable while a save reloads it.
  const list = () => remotes()?.remotes ?? [];
  const tracked = () => props.tracked ?? 'origin';
  const target = () => add() ? tracked() === 'upstream' ? 'fork' : 'upstream' : tracked();
  const urlOf = (name: string) => list().find(item => item.name === name)?.url ?? undefined;
  const address = (url?: string | null) => repositoryName(url) ?? t().hidden;
  const known = () => {
    const rows = new Map<string, string>();
    for (const { url } of list()) {
      const key = repositoryName(url);
      if (url && key && !rows.has(key)) rows.set(key, url);
    }
    return rows;
  };
  const chosen = () => choice() ?? repositoryName(urlOf(tracked())) ?? [...known().keys()][0] ?? other;
  const custom = () => chosen() === other;
  const name = () => custom() ? typedName() ?? target() : target();
  const url = () => custom() ? typedUrl() : known().get(chosen()) ?? '';
  const same = () => custom() ? url() === urlOf(name()) : repositoryName(urlOf(name())) === chosen();
  const nameError = () => name() && !validName(name()) ? t().invalidName : '';
  const urlError = () => url() && !validUrl(url()) ? t().invalidUrl : '';
  const locked = () => !writable() || busy() || saving() || !remotes();
  const ready = () => !locked() && !!name() && !!url() && !nameError() && !urlError() && !same();
  const action = () => add() ? t().add : common().repository;
  const id = createUniqueId();
  let visit: AbortController | undefined;
  let section: HTMLElement | undefined;

  async function read(signal: AbortSignal, outcome?: Notice) {
    if (!remotes()) setNotice('loading');
    try {
      await props.source.listRemotes(signal);
      if (!signal.aborted) setNotice(outcome);
    } catch {
      if (!signal.aborted) setNotice('loadError');
    }
  }
  function focus(target: string) {
    requestAnimationFrame(() => {
      const active = document.activeElement;
      if (section?.isConnected && (active === document.body || active === section.closest('dialog'))) {
        section.querySelector<HTMLElement>(target)?.focus();
      }
    });
  }
  createEffect(() => [props.source, attempt()], () => {
    const controller = visit = new AbortController();
    void read(controller.signal).then(() => { if (attempt()) focus('button:enabled, [data-notice]'); });
    return () => controller.abort();
  });
  function edit(change: () => void) {
    setNotice(undefined);
    change();
  }

  async function save() {
    const expected = remotes()?.revision;
    const signal = visit?.signal;
    if (!expected || !signal || signal.aborted || !ready()) return;
    const body = { name: name(), url: url(), expected };
    setConfirm(false);
    setSaving(true);
    try {
      await props.source.saveRemote(body);
      if (!signal.aborted) props.saved(t().saved);
    } catch (error) {
      if (signal.aborted) return;
      setSaving(false);
      const status = error instanceof HttpError ? error.status : undefined;
      if (status === 400) setNotice('invalid');
      else await read(signal, status === 409 ? 'conflict' : 'unknown');
      focus('[data-notice]');
    }
  }

  return (
    <section ref={section} class="maintenance-stack device-update__remotes" aria-label={t().title}>
      <Show when={saving()}><JobStatus title={action()} locale={props.locale} /></Show>
      <Show when={remotes() || saving()}>
        <For each={list()} fallback={<p class="cw-supporting-text">{t().empty}</p>}>{item =>
          <p data-remote={item.name}>{joined(item.name, address(item.url))}</p>
        }</For>
        <SelectField label={t().title} value={chosen()} disabled={locked()}
          options={[...[...known().keys()].map(value => ({ value, label: value })), { value: other, label: t().other }]}
          onChange={value => edit(() => setChoice(value))} />
        <Show when={custom()}>
          <label class="cw-manual-field">
            {t().name}
            <input type="text" autocomplete="off" autocapitalize="none" spellcheck={false} value={name()}
              readonly={locked()} aria-describedby={nameError() ? id + '-name' : undefined} aria-invalid={nameError() ? 'true' : undefined}
              onInput={event => { const value = event.currentTarget.value.trim(); edit(() => setTypedName(value)); }} />
          </label>
          <Show when={nameError()}><p role="alert" id={id + '-name'}>{nameError()}</p></Show>
          <label class="cw-manual-field">
            {t().url}
            <input type="text" inputmode="url" autocomplete="off" autocapitalize="none" spellcheck={false}
              value={url()} readonly={locked()} aria-describedby={id + '-url'} aria-invalid={urlError() ? 'true' : undefined}
              onInput={event => { const value = event.currentTarget.value.trim(); edit(() => setTypedUrl(value)); }} />
          </label>
          <p class="cw-supporting-text" id={id + '-url'} role="status">{urlError() || t().help}</p>
        </Show>
        <Checkbox label={t().add} checked={add()} disabled={locked()}
          onChange={value => edit(() => { setAdd(value); setTypedName(undefined); })} />
        <Button class="device-update__remote-submit" disabled={!ready()} aria-haspopup="dialog"
          onClick={() => setConfirm(true)}>{action()}</Button>
      </Show>
      <Show when={notice() ?? (!writable() ? 'readOnly' as const : undefined)}>{key =>
        <p class="cw-supporting-text" role="status" tabindex="-1" data-notice={key()}>
          <Show when={key() === 'loading'}><Spinner size="sm" /> </Show>{t()[key()]}
        </p>
      }</Show>
      <Show when={notice() === 'loadError'}>
        <Button size="sm" class="device-update__remote-retry" onClick={() => setAttempt(value => value + 1)}>{common().retry}</Button>
      </Show>
      <Show when={confirm()}>
        <ConfirmDialog class="device-update__confirm" title={action()} confirmLabel={action()}
          body={joined(t().prompt, name(), custom() ? url() : chosen())} cancelLabel={common().cancel} closeLabel={common().close}
          disabled={!ready()} onConfirm={() => void save()} onClose={() => setConfirm(false)} />
      </Show>
    </section>
  );
}
