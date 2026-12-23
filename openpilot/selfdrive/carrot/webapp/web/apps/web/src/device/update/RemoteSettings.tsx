import { createEffect, createSignal, createUniqueId, For, Show } from 'solid-js';
import { HttpError, type GitRemote, type GitRemotes } from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { PreferenceRow } from '@/shared/ui/preference-row';
import { labels } from './labels';
import { remoteLabels } from './remote-labels';
import { validName, validUrl } from './remotes';
import type { UpdateSource } from './source';

type Notice = 'loading' | 'saving' | 'saved' | 'loadError' | 'conflict' | 'unknown' | 'invalid' | 'browsing' | 'browseError';

export function RemoteSettings(props: { locale: Locale; source: UpdateSource; showBranches: () => void }) {
  const t = () => remoteLabels[props.locale];
  const common = () => labels[props.locale];
  const writable = props.source.canSaveRemote;
  const [snapshot, setSnapshot] = createSignal<GitRemotes>();
  const [notice, setNotice] = createSignal<Notice>();
  const [editor, setEditor] = createSignal<GitRemote | 'add'>();
  const [name, setName] = createSignal('');
  const [url, setUrl] = createSignal('');
  const [confirm, setConfirm] = createSignal(false);
  const [attempt, setAttempt] = createSignal(0);
  const adding = () => editor() === 'add';
  const existing = () => {
    const remote = editor();
    return remote === 'add' ? undefined : remote;
  };
  const duplicate = () => adding() && snapshot()?.remotes.some(item => item.name === name());
  const nameError = () => duplicate() ? t().duplicate : name() && !validName(name()) ? t().invalidName : '';
  const urlError = () => url() && !validUrl(url()) ? t().invalidUrl : '';
  const disabled = () => props.source.busy() || notice() === 'saving' || notice() === 'browsing';
  const message = () => {
    const key = notice();
    return key ? t()[key] : !writable() ? t().readOnly : '';
  };
  const ready = () => writable() && !disabled() && !!editor() && !!snapshot()
    && !!name() && !!url() && !nameError() && !urlError() && url() !== existing()?.url;
  const id = createUniqueId();
  let visit: AbortController | undefined;
  let section: HTMLElement | undefined;
  let invoker: HTMLElement | undefined;

  function focus(selector: string) {
    requestAnimationFrame(() => section?.querySelector<HTMLElement>(selector)?.focus());
  }

  async function read(signal: AbortSignal, outcome?: 'conflict' | 'unknown') {
    setSnapshot(undefined);
    setNotice('loading');
    try {
      const data = await props.source.listRemotes(signal);
      if (signal.aborted) return;
      setSnapshot(data);
      setNotice(outcome);
    } catch {
      if (!signal.aborted) setNotice('loadError');
    }
  }

  createEffect(() => [props.source, writable(), attempt()], () => {
    const controller = visit = new AbortController();
    setEditor(undefined);
    setConfirm(false);
    const loaded = read(controller.signal);
    if (attempt()) void loaded.then(() => {
      if (!controller.signal.aborted) focus('button:enabled, [role=status]');
    });
    return () => controller.abort();
  });

  function edit(remote: GitRemote | 'add') {
    if (disabled() || !writable()) return;
    invoker = document.activeElement instanceof HTMLElement ? document.activeElement : undefined;
    setName(remote === 'add' ? '' : remote.name);
    setUrl(remote === 'add' ? '' : remote.url ?? '');
    setEditor(remote);
    setNotice(undefined);
    focus('input');
  }

  async function browse(item: GitRemote) {
    const data = snapshot();
    const signal = visit?.signal;
    if (!data || !signal || signal.aborted || disabled()) return;
    const opener = document.activeElement;
    setNotice('browsing');
    try {
      await props.source.browseRemote(item.name, data.revision, signal);
      if (signal.aborted) return;
      setNotice(undefined);
      requestAnimationFrame(() => {
        if (signal.aborted || !props.source.discovered() || document.querySelector('dialog[open]')) return;
        if (opener instanceof HTMLElement) opener.focus();
        props.showBranches();
      });
    } catch (error) {
      if (signal.aborted) return;
      if (error instanceof HttpError && error.status === 409) await read(signal, 'conflict');
      else setNotice('browseError');
      if (!signal.aborted) focus('[data-notice]');
    }
  }

  function cancel() {
    setEditor(undefined);
    setNotice(undefined);
    setUrl('');
    requestAnimationFrame(() => invoker?.focus());
  }

  async function save() {
    const data = snapshot();
    const signal = visit?.signal;
    if (!data || !signal || signal.aborted || !confirm() || !ready()) return;
    setConfirm(false);
    setNotice('saving');
    try {
      const result = await props.source.saveRemote({ name: name(), url: url(), expected: data.revision });
      if (signal.aborted) return;
      setSnapshot(result);
      setNotice('saved');
    } catch (error) {
      if (signal.aborted) return;
      if (error instanceof HttpError && error.status === 400) {
        setNotice('invalid');
        focus('input');
        return;
      }
      setEditor(undefined);
      await read(signal, error instanceof HttpError && error.status === 409 ? 'conflict' : 'unknown');
    }
    if (signal.aborted) return;
    setEditor(undefined);
    setUrl('');
    focus('[role=status], [role=alert]');
  }

  return (
    <section ref={section} class="app-prefs-group device-update__remotes" aria-labelledby={id}>
      <h2 class="cw-section-title" id={id}>{t().title}</h2>
      <Show when={snapshot()}>{data => <>
        <div hidden={!!editor()}>
          <div class="app-prefs-group">
            <Show when={data().remotes.length} fallback={<p class="cw-supporting-text">{t().empty}</p>}>
              <ul class="system-list preference-list">
                <For each={data().remotes}>{item =>
                  <PreferenceRow label={item.name} help={item.url ?? t().hidden}>
                    <div class="app-prefs-group__actions">
                      <Show when={props.source.canBrowseRemote()}>
                        <Button size="sm" aria-label={t().browse + ' · ' + item.name} aria-haspopup="dialog"
                          disabled={disabled() || !props.source.report() || props.source.state() === 'error'}
                          onClick={() => void browse(item)}>{t().browse}</Button>
                      </Show>
                      <Show when={writable()}>
                        <Button size="sm" variant="ghost" aria-label={t().edit + ' · ' + item.name} disabled={disabled()}
                          onClick={() => edit(item)}>{t().edit}</Button>
                      </Show>
                    </div>
                  </PreferenceRow>
                }</For>
              </ul>
            </Show>
            <Show when={writable()}>
              <div class="app-prefs-group__actions">
                <Button size="sm" disabled={disabled()} onClick={() => edit('add')}>{t().add}</Button>
              </div>
            </Show>
          </div>
        </div>
        <Show when={editor()}>
          <form class="app-prefs-group" onSubmit={event => {
            event.preventDefault();
            if (ready()) setConfirm(true);
          }} onKeyDown={event => {
            if (event.key === 'Escape' && !event.isComposing && !confirm() && !disabled()) cancel();
          }}>
            <Show when={adding()} fallback={<p class="system-row__title">{name()}</p>}>
              <label class="cw-manual-field">
                {t().name}
                <input type="text" autocomplete="off" autocapitalize="none" spellcheck={false} required
                  readonly={disabled()} aria-describedby={nameError() ? id + '-name' : undefined} aria-invalid={nameError() ? 'true' : undefined}
                  onInput={event => { setName(event.currentTarget.value.trim()); setNotice(undefined); }} />
              </label>
              <Show when={nameError()}><p role="alert" id={id + '-name'}>{nameError()}</p></Show>
            </Show>
            <label class="cw-manual-field">
              {t().url}
              <input type="text" inputmode="url" autocomplete="off" autocapitalize="none" spellcheck={false} required
                value={url()} readonly={disabled()} aria-describedby={id + '-url'} aria-invalid={urlError() ? 'true' : undefined}
                onInput={event => { setUrl(event.currentTarget.value.trim()); setNotice(undefined); }} />
            </label>
            <p class="cw-supporting-text" id={id + '-url'} role="status">{urlError() || t().help}</p>
            <div class="app-prefs-group__actions">
              <Button size="sm" disabled={disabled()} onClick={cancel}>{common().cancel}</Button>
              <Button size="sm" type="submit" variant="primary" disabled={!ready()} aria-haspopup="dialog">{t().review}</Button>
            </div>
          </form>
        </Show>
      </>}</Show>
      <p class="cw-supporting-text" role="status" tabindex="-1" data-notice={notice()}>
        <Show when={notice() === 'loading' || notice() === 'saving' || notice() === 'browsing'}><Spinner size="sm" /> </Show>
        {message()}
      </p>
      <Show when={notice() === 'loadError'}>
        <div class="app-prefs-group__actions">
          <Button size="sm" onClick={() => setAttempt(value => value + 1)}>{common().retry}</Button>
        </div>
      </Show>
      <Show when={confirm()}>
        <Dialog open class="device-update__confirm" title={adding() ? t().add : t().edit} closeLabel={common().close}
          describedBy={id + '-review'} onClose={() => setConfirm(false)} footer={<>
            <Button size="sm" onClick={() => setConfirm(false)}>{common().cancel}</Button>
            <Button size="sm" variant="primary" disabled={!ready()} onClick={() => void save()}>{t().save}</Button>
          </>}>
          <div class="app-prefs-group" id={id + '-review'}>
            <p>{adding() ? t().addPrompt : t().editPrompt}</p>
            <dl class="device-update__versions">
              <dt>{t().name}</dt><dd>{name()}</dd>
              <Show when={existing()}><dt>{t().previous}</dt><dd>{existing()?.url ?? t().hidden}</dd></Show>
              <dt>{t().next}</dt><dd>{url()}</dd>
            </dl>
          </div>
        </Dialog>
      </Show>
    </section>
  );
}
