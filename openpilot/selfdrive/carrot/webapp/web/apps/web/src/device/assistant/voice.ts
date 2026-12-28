import type { Locale } from '@/shared/lib/shell-copy';
import '../../../../../../../web/src/features/tools/assistant.js';
import { driveAccessEnabled, executeDriveCommand } from '../../../../../../../web/src/features/tools/assistant_drive.js';
import { createLocalVoice } from '../../../../../../../web/src/features/tools/local_voice.js';
import { assignSpokenSetting } from '../../../../../../../web/src/features/tools/spoken_setting.js';
import { gitToolsPath, infoHref } from '../menus.ts';
import { catalogLinks, itemTitle, searchSettings, settingOf } from '../settings/queries.ts';
import type { createSettingsSource } from '../settings';
import { labels } from './labels.ts';

export type PhoneSearch = { id: string; text: string; rows: ReturnType<typeof searchSettings> };
type VoiceHost = {
  settings: Pick<ReturnType<typeof createSettingsSource>, 'catalog' | 'reload'>;
  locale: () => Locale;
  search: () => string | PhoneSearch | undefined;
  show: (search: PhoneSearch) => void;
  /** Show a setting in its list, by its address. */
  reveal: (href: string) => void;
  navigate: (href: string) => void;
  notify: (text: string) => void;
};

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

const afterPaint = () => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));

/** Don't take the page away from someone who answers a dialog. A search and the window of one setting may go. */
const occupied = () => document.querySelectorAll('dialog[open]:not(.command-palette)').length > (settingOf(location.search) ? 1 : 0);

/** Give the installed web's assistant this web's pages. It finds them as globals, as the Android app finds CarrotLocalVoice. */
export function installVoice(host: VoiceHost) {
  async function openAssistantSetting(name: string) {
    const link = catalogLinks(await host.settings.catalog()).get(name);
    if (!link) return 'unavailable';
    if (document.hidden || occupied()) return 'failed';
    host.reveal(link);
    // The settings page may still have to read its catalog.
    for (let tries = 0; tries < 30; tries++) {
      await new Promise(resolve => setTimeout(resolve, 100));
      const row = document.querySelector<HTMLElement>('[data-setting="' + CSS.escape(name) + '"]');
      if (!document.hidden && (row?.offsetParent || settingOf(location.search) === name)) return 'opened';
    }
    return 'failed';
  }

  async function openAssistantPanel(action: string) {
    if (document.hidden) throw new Error('Keep Carrot Web visible');
    if (occupied()) throw new Error('Close the current dialog first');
    if (!Object.hasOwn(panels, action)) throw new Error('Unknown Tools panel');
    const [href, opened] = panels[action];
    host.navigate(href);
    await afterPaint();
    if (location.pathname + location.search !== href) throw new Error('Tools page did not open');
    return opened ? 'opened' : 'needs_input';
  }

  async function findPhoneSettings(text: string, id: string) {
    const data = await host.settings.catalog();
    if (document.hidden) return null;
    const rows = searchSettings(data, text, host.locale());
    host.show({ id, text, rows });
    await afterPaint();
    // The words were spoken. A focused input would hold back the next command and open the keyboard.
    if (document.activeElement instanceof HTMLInputElement) document.activeElement.blur();
    const first = rows[0]?.name;
    const spoken = (locale: Locale) => first ? itemTitle(data.items[first], first, locale).split(/[:：]/, 1)[0].trim() : '';
    return { status: 'found', total: rows.length, firstKo: spoken('ko'), firstEn: spoken('en') };
  }

  function phoneSearchResultName(id: string, position: number) {
    const search = host.search();
    return !document.hidden && typeof search === 'object' && search.id === id && search.rows[position - 1]?.name || null;
  }

  async function catalog() {
    const data = await host.settings.catalog(undefined, { timeoutMs: 4000 });
    return Object.entries(data.items).map(([name, item]) => ({
      name, title: item.title.ko, etitle: item.title.en, min: item.min ?? undefined, max: item.max ?? undefined,
    }));
  }

  Object.assign(globalThis, {
    getUIText: (key: string, fallback: string) =>
      (labels[host.locale()] as Record<string, string>)[key.replace(/^assistant_/, '')] ?? fallback,
    assistantOccupied: occupied, openAssistantSetting, openAssistantPanel, findPhoneSettings, phoneSearchResultName,
    applyRestoredSettingValuesToRenderedItems: host.settings.reload,
    CarrotToolsRuntime: { logNotice: host.notify },
    CarrotLocalVoice: createLocalVoice(openAssistantSetting, driveAccessEnabled, executeDriveCommand, Date.now,
      (spoken, value, id, expires, deps) => assignSpokenSetting(spoken, value, id, expires, { ...deps, catalog })),
  });
}
