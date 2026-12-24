import { createEffect, createSignal } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type AssistantPermissionRequest, type AssistantReply, type AssistantRequest } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { gitToolsPath, infoHref } from '../menus';
import { catalogLinks } from '../settings/queries';
import type { createSettingsSource } from '../settings';
import { restoredToken, roleKey, validToken } from './session';

type Commands = Extract<AssistantReply, { status: 'commands' }>;
type Command = Extract<AssistantPermissionRequest, { action: 'execute' }>['command'];
type Receipt = Extract<AssistantRequest, { action: 'acknowledge' }>['receipt'];
type Outcome = Extract<Receipt, { channel: 'tools' }>['outcome'];
type Host = {
  settings: ReturnType<typeof createSettingsSource>;
  locale: () => Locale;
  navigate: (href: string) => void;
};
export type Received = { channel: 'screen' | 'settings' | 'tools' | 'drive'; done: boolean; at: number };

const path = '/api/v1/assistant/connection';
const intervalMs = 3000;
const slowMs = 30000;

// The screen that offers each panel. `true` means the page itself is the panel;
// anywhere else the user still has to choose a file or confirm something there.
const panels: Record<string, [href: string, opened: boolean]> = {
  tools: ['/system', true], device_info: [infoHref, true], car_select: ['/system/vehicle', true],
  bluetooth: ['/system/diagnostics/bluetooth', true], assistant: ['/system/diagnostics/assistant', true],
  egpu: ['/system/models?panel=gpu', true], view_settings: ['/settings', true],
  git_branch: [gitToolsPath, true], git_log: [gitToolsPath, true], git_reset_repo: [gitToolsPath, false],
  language: ['/system', false], web_settings: ['/system', false],
  restore_settings: ['/system/backup', false], copy_settings: ['/system/backup', false],
  qr_backup_settings: ['/system/backup', false], qr_restore_settings: ['/system/backup', false],
};

/** Don't take the page away from someone who is typing or answering a dialog. */
function occupied() {
  const active = document.activeElement;
  return !!document.querySelector('dialog[open]')
    || (active instanceof HTMLElement && (active.isContentEditable
      || active.matches('input:read-write, textarea:read-write, select')));
}

/** Only the Android app understands this address. It answers with an event for the same request. */
function openPhoneMap(command: Command): Promise<boolean> {
  if (!/\bCarrotAssistPhone\/1\b/.test(navigator.userAgent)) return Promise.resolve(false);
  return new Promise(resolve => {
    const finish = (opened: boolean) => {
      clearTimeout(timer);
      window.removeEventListener('carrot-phone-result', receive);
      resolve(opened);
    };
    const receive = (event: Event) => {
      const detail = (event as CustomEvent<{ id?: unknown; status?: unknown } | null>).detail;
      if (detail?.id === command.id) finish(detail.status === 'requested');
    };
    const timer = window.setTimeout(() => finish(false), Math.min(3500, command.expires_at - Date.now()));
    window.addEventListener('carrot-phone-result', receive);
    location.assign(`carrotassist://phone/naver_map/${command.id}?expires=${command.expires_at}`);
  });
}

/** Take waiting ChatGPT requests while this page is visible, run each once and report the result. */
export function createCommands(host: Host) {
  const [received, setReceived] = createSignal<Received>();
  const [lost, setLost] = createSignal<string>();
  const receipts = new Map<string, { expires: number; receipt: Receipt }>();

  async function open(href: string) {
    host.navigate(href);
    await new Promise(resolve => requestAnimationFrame(resolve));
    return location.pathname + location.search === href && !document.hidden;
  }

  // An unanswered request keeps its ID, and the device repeats its first result for that ID.
  async function execute(role: 'settings' | 'tools', command: Command): Promise<Outcome | undefined> {
    let token: string | null = null;
    try { token = localStorage.getItem(roleKey(role)); } catch { /* Storage may be blocked. */ }
    if (!validToken(token)) return { status: 'denied' };
    const locale = host.locale();
    try {
      const reply = await apiJson('post', role === 'tools' ? '/api/v1/assistant/tools' : '/api/v1/assistant/settings', {
        body: { action: 'execute', token, command, locale: locale === 'zh-Hans' ? 'zh' : locale },
        timeoutMs: 10000,
      });
      if (reply.status === 'result') return { status: 'result', result: reply.result };
      return reply.status === 'blocked' ? { status: 'blocked', reason: reply.reason } : { status: 'unverified' };
    } catch (error) {
      if (error instanceof HttpError && error.status === 403) return { status: 'denied' };
      return error instanceof HttpError && error.status && error.status < 500 ? { status: 'unverified' } : undefined;
    }
  }

  async function runTools(command: Command): Promise<Outcome | undefined> {
    const outcome = await execute('tools', command);
    if (command.operation !== 'open' || outcome?.status !== 'result' || outcome.result.status !== 'needs_input') return outcome;
    const { action } = outcome.result;
    if (action === 'naver_map') {
      return await openPhoneMap(command) ? { status: 'result', result: { status: 'requested', action } } : { status: 'unverified' };
    }
    const panel = Object.hasOwn(panels, action) ? panels[action] : undefined;
    if (!panel || !await open(panel[0])) return { status: 'unverified' };
    return { status: 'result', result: { status: panel[1] ? 'opened' : 'needs_input', action } };
  }

  async function runScreen(name: string) {
    const link = catalogLinks(await host.settings.catalog()).get(name);
    return !!link && open(link);
  }

  const succeeded = (receipt: Receipt) => receipt.channel === 'screen' ? receipt.opened
    : receipt.outcome.status === 'result' && receipt.outcome.result.status !== 'failed';

  createEffect(() => supportsFeature(host.settings.capabilities(), 'assistant_connection'), supported => {
    if (!supported) return;
    let timer: number | undefined;
    let busy = false;
    let stopped = false;
    let delay = intervalMs;

    async function answer(browser_token: string, id: string, expires: number, run: () => Promise<Receipt | undefined>) {
      if (stopped || document.hidden || Date.now() >= expires) return;
      let receipt = receipts.get(id)?.receipt;
      if (!receipt) {
        receipt = await run();
        if (!receipt) return;
        receipts.set(id, { expires, receipt });
        setReceived({ channel: receipt.channel, done: succeeded(receipt), at: Date.now() });
        if (receipt.channel === 'settings' && receipt.outcome.status === 'result' && receipt.outcome.result.status === 'applied')
          host.settings.reload();
      }
      // The relay may have dropped the request meanwhile. A lost answer is sent again with the next poll.
      await apiJson('post', path, { body: { action: 'acknowledge', browser_token, id, receipt } }).catch(() => {});
    }

    async function take(token: string, { screen, settings, tools }: Commands) {
      if (settings && !(settings.operation === 'commit' && occupied())) {
        await answer(token, settings.id, settings.expires_at, async () => {
          const outcome = await execute('settings', settings);
          return outcome && { channel: 'settings', outcome };
        });
      }
      if (tools && !occupied()) {
        await answer(token, tools.id, tools.expires_at, async () => {
          const outcome = await runTools(tools);
          return outcome && { channel: 'tools', outcome };
        });
      }
      if (screen && !occupied()) {
        await answer(token, screen.id, screen.expires_at, async () => ({ channel: 'screen', opened: await runScreen(screen.name) }));
      }
    }

    async function poll() {
      const token = restoredToken();
      if (busy || stopped || document.hidden || !token || token === lost()) return;
      busy = true;
      try {
        const reply = await apiJson('post', path, { body: { action: 'poll', browser_token: token }, timeoutMs: 15000 });
        delay = intervalMs;
        if (restoredToken() !== token) return;
        if (reply.status === 'expired') setLost(token);
        else if (reply.status === 'commands') {
          for (const [id, { expires }] of receipts) if (expires <= Date.now()) receipts.delete(id);
          if (reply.drive_refused) setReceived({ channel: 'drive', done: false, at: Date.now() });
          await take(token, reply);
        }
      } catch {
        // Another visible page may have asked first, or the relay is away.
        delay = Math.min(slowMs, delay * 2);
      } finally {
        busy = false;
      }
    }

    function schedule() {
      clearTimeout(timer);
      if (stopped || document.hidden) return;
      timer = window.setTimeout(() => void poll().finally(schedule), delay);
    }
    document.addEventListener('visibilitychange', schedule);
    schedule();
    return () => {
      stopped = true;
      clearTimeout(timer);
      document.removeEventListener('visibilitychange', schedule);
    };
  });

  return { received, lost };
}

export type CommandSource = ReturnType<typeof createCommands>;
