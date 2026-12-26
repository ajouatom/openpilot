import { createSignal } from 'solid-js';
import { LOCALES, MESSAGES, type Locale, type LocaleOption, type MessageKey } from './messages';

// Shared with the intro template so the language chosen during first-run
// setup carries into Carrot Web on the same origin.
const STORAGE_KEY = 'cw-locale';

export function isLocale(value: unknown): value is Locale {
  return value === 'ko' || value === 'en' || value === 'zh-Hans';
}

export function detectLocale(): Locale {
  try {
    const saved = localStorage.getItem(STORAGE_KEY);
    if (isLocale(saved)) return saved;
  } catch {
    // Storage can be unavailable in private or embedded contexts.
  }
  const languages = typeof navigator !== 'undefined'
    ? [...(Array.isArray(navigator.languages) ? navigator.languages : []), navigator.language || '']
    : [];
  for (const raw of languages) {
    const tag = String(raw).toLowerCase();
    if (tag.startsWith('ko')) return 'ko';
    if (tag.startsWith('zh')) return 'zh-Hans';
    if (tag.startsWith('en')) return 'en';
  }
  return 'ko';
}

const [locale, setLocaleSignal] = createSignal<Locale>(detectLocale());

export { locale, LOCALES };

/** Localized labels for reserved names that must stay unique across a language switch. */
export function translatedLabels(key: MessageKey): string[] {
  return LOCALES.map(({ id }) => MESSAGES[id][key]);
}

export function localeLabel(id: Locale): string {
  return LOCALES.find((item) => item.id === id)?.name ?? id;
}

export function setLocale(next: Locale): void {
  if (!isLocale(next)) return;
  setLocaleSignal(next);
  try {
    localStorage.setItem(STORAGE_KEY, next);
  } catch {
    // Preference simply won't persist.
  }
  if (typeof document !== 'undefined') {
    document.documentElement.lang = next;
  }
}

export function initLocale(): void {
  if (typeof document === 'undefined') return;
  document.documentElement.lang = locale();
}

export function t(key: MessageKey, vars?: Record<string, string | number>): string {
  const pack = MESSAGES[locale()] ?? MESSAGES.ko;
  const template = pack[key] ?? MESSAGES.ko[key] ?? key;
  if (!vars) return template;
  return template.replace(/\{(\w+)\}/g, (match, name: string) =>
    Object.prototype.hasOwnProperty.call(vars, name) ? String(vars[name]) : match,
  );
}

const numberFormats = new Map<Locale, Intl.NumberFormat>();

export function formatNumber(value: number): string {
  try {
    const language = locale();
    let formatter = numberFormats.get(language);
    if (!formatter) {
      formatter = new Intl.NumberFormat(language);
      numberFormats.set(language, formatter);
    }
    return formatter.format(value);
  } catch {
    return String(value);
  }
}

export type { Locale, LocaleOption, MessageKey };
