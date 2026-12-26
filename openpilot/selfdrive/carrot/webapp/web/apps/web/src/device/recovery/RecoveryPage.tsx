import { Show, createEffect, createSignal, createUniqueId, onSettled } from 'solid-js';
import { createPreferences, defaultLocale, savedLocale } from '@carrot/device-entry';
import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';
import { SegmentedControl, Toast } from '@carrot/ui';
import { createToast } from '@/shared/lib/toast';
import { setThemeMode, themeMode, type ThemeMode } from '@/shared/theme';
import { TerminalKeys, useTerminalViewport } from '@/widgets/terminal/presentation';
import { createClipboard } from '../terminal/clipboard';
import { GuestActivity } from '../terminal/guest-activity';
import { onReturn } from '../terminal/keep-connected';
import { labels as terminalLabels } from '../terminal/labels';
import { createOwner } from '../terminal/owner-socket';
import { mountSession, type SessionState } from '../terminal/session';
import '../terminal/terminal.css';
import { recoveryCopy } from './copy';
import { labels } from './labels';
import { RecoveryGit } from './RecoveryGit';
import { RecoverySupport } from './RecoverySupport';
import { RecoveryTools } from './RecoveryTools';
import './recovery.css';

const retryMs = 1250;

/** The page on port 6999, which also answers while the device builds or cannot start openpilot. */
export function RecoveryPage() {
  useTerminalViewport();
  const toast = createToast();
  const [features, setFeatures] = createSignal<Capabilities>();
  const preferences = createPreferences(features);
  const locale = () => savedLocale() ?? defaultLocale(preferences.data()?.web_language);
  const t = () => labels[locale()];
  const keys = () => ({ ...terminalLabels[locale()], ...recoveryCopy.keys });
  const owner = createOwner(() => supportsFeature(features(), 'support_stream'), () => true, preferences);
  const [state, setState] = createSignal<SessionState>('connecting');
  const [link, setLink] = createSignal<'connecting' | 'connected' | 'reconnecting'>('connecting');
  const [ctrl, setCtrl] = createSignal(false);
  const [path, setPath] = createSignal('');
  const [supportOpen, setSupportOpen] = createSignal(false);
  const hint = createUniqueId();
  let host!: HTMLDivElement;
  let session: ReturnType<typeof mountSession> | undefined;
  const clipboard = createClipboard(() => session, toast.show, locale);
  let timer: number | undefined;
  let attempt: AbortController | undefined;

  createEffect(locale, value => { document.documentElement.lang = value; });

  /** Opens a shell once the device answers. Until then the last output stays readable. */
  async function connect() {
    clearTimeout(timer);
    attempt?.abort();
    const request = attempt = new AbortController();
    try {
      const found = await apiJson('get', '/api/v1/capabilities', { signal: request.signal, timeoutMs: 5000 });
      if (request.signal.aborted) return;
      // After an update and a restart the page belongs to the previous version.
      const known = features()?.server_build_id;
      if (known && known !== found.server_build_id) return location.reload();
      // Read again what the device knew before it was gone.
      setFeatures(found);
      if (session) session.connect();
      else session = mountSession(host, hint, { labels: keys, state: changed, ctrl: setCtrl, path: setPath, typed: owner.wrote });
      owner.connect();
    } catch {
      if (!request.signal.aborted) lost();
    }
  }
  /** The page has no offline screen. It opens a new shell by itself after the old one ends. */
  function lost() {
    setLink('reconnecting');
    clearTimeout(timer);
    timer = window.setTimeout(connect, retryMs);
  }
  function changed(next: SessionState) {
    setState(next);
    if (next === 'connected') setLink('connected');
    else if (next !== 'connecting' && next !== 'ending') lost();
  }
  onSettled(() => {
    void connect();
    const release = onReturn(stale => { if (stale || state() !== 'connected') void connect(); });
    return () => {
      release();
      clearTimeout(timer);
      attempt?.abort();
      session?.dispose();
    };
  });
  createEffect(keys, text => session?.localize(text));

  const connected = () => state() === 'connected';
  const themes = () => (['system', 'light', 'dark'] as const).map(value => ({ value, label: t()[value] }));

  return (
    <main class="recovery-wrap">
      <h1 class="cw-visually-hidden">Carrot Recovery</h1>
      <div class="system-terminal-shell" data-terminal={state()}>
        <header class="recovery-head">
          <div class="recovery-status">
            <p class="recovery-link" role="status">{t()[link()]}</p>
            <SegmentedControl ariaLabel={t().theme} size="sm" value={themeMode()} options={themes()}
              onChange={value => setThemeMode(value as ThemeMode)} />
          </div>
          <div class="recovery-toolbar">
            <code class="system-terminal__path" title={path()}>{path()}</code>
            <div class="recovery-toolbar__actions">
              <RecoveryGit locale={locale()} features={features()} notice={toast.show} />
              <RecoveryTools locale={locale()} features={features()} notice={toast.show} />
              <RecoverySupport owner={owner} locale={locale()} available={!features() || supportsFeature(features(), 'support_stream')}
                started={() => toast.show(t().started)} ended={() => toast.show(t().ended)} notice={toast.message()} onOpenChange={setSupportOpen} />
              <button type="button" class="system-terminal__reconnect" onClick={() => {
                setLink('connecting');
                void connect();
              }}>{recoveryCopy.reconnect}</button>
            </div>
          </div>
        </header>
        <div class="terminal-screen" role="region" aria-label={t().terminal}>
          <div class="terminal-host" ref={host} />
          <span id={hint} class="cw-visually-hidden">{terminalLabels[locale()].hint}</span>
        </div>
        <GuestActivity owner={owner} locale={locale()} />
        <TerminalKeys labels={keys()} enter={terminalLabels[locale()].enter} connected={connected()} ctrl={ctrl()}
          onKey={id => id === 'copy' || id === 'paste' ? clipboard.press(id) : session?.key(id)} />
      </div>
      <clipboard.View />
      <Show when={!supportOpen()}><Toast message={toast.message()} /></Show>
    </main>
  );
}
