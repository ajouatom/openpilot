import { formatNumber, locale as activeLocale, t, type Locale } from '@/shared/i18n';
import type {
  LocalizedItemCopy,
  LocalizedLabelSet,
  PopularValueBucket,
  PopularValueSummary,
  SettingCategory,
  SettingControlKind,
  SettingGroup,
  SettingItem,
  SettingSearchHit,
  SettingSection,
  SettingValue,
  SettingsCatalog,
  SettingsCatalogFixture,
} from './types';
import fixtureData from './generated/settings-catalog.json';
import { settingUnits } from './units';

export type LocaleKey = 'ko' | 'en' | 'zh';

export function localeKey(locale: Locale): LocaleKey {
  return locale === 'zh-Hans' ? 'zh' : locale;
}

export function localizedText(
  labels: LocalizedLabelSet | null | undefined,
  locale: Locale,
  fallback = '',
): string {
  if (!labels) return fallback;
  const key = localeKey(locale);
  const order: LocaleKey[] = [key, 'ko', 'en', 'zh'];
  for (const lang of order) {
    const value = labels[lang];
    if (typeof value === 'string' && value.trim()) return value;
  }
  return fallback;
}

export function itemCopy(item: SettingItem, locale: Locale): LocalizedItemCopy {
  const key = localeKey(locale);
  return item.labels[key] ?? item.labels.ko;
}

export function itemTitle(item: SettingItem, locale: Locale): string {
  const title = itemCopy(item, locale).title || item.name;
  // Keep units, mode numbers and legacy annotations unless the trailing
  // number is exactly the raw default already shown in the detail sheet.
  const suffix = typeof item.default === 'number' ? `(${item.default})` : '';
  return suffix && title.endsWith(suffix) ? title.slice(0, -suffix.length).trimEnd() || title : title;
}

export function itemDescription(item: SettingItem, locale: Locale): string {
  return itemCopy(item, locale).descr;
}

/** Splits inline numbered option hints ("0: ... 1: ... 2: ...") onto readable lines. */
export function itemDescriptionLines(item: SettingItem, locale: Locale): string[] {
  const raw = itemDescription(item, locale);
  if (!raw) return [];
  if (/(?:^|\s)0:\s/.test(raw) && /\s1:\s/.test(raw)) {
    return raw
      .split(/\s+(?=\d+:\s)/)
      .map((line) => line.trim())
      .filter(Boolean);
  }
  return [raw];
}

export function linksToModelSettings(item: SettingItem): boolean {
  return item.name === 'ShareData' || item.name.startsWith('Onnx');
}

export function optionLabels(item: SettingItem, locale: Locale): string[] {
  if (!item.options) return [];
  const key = localeKey(locale);
  const preferred = item.options[key];
  if (Array.isArray(preferred) && preferred.length) return preferred;
  return item.options.ko ?? [];
}

/**
 * carrot_settings.json has one string param (SoundLanguageSetting) whose
 * choices live in the legacy settings page instead of the catalog. Keep that
 * small mapping in the domain model so the editor can render a real select.
 */
const STRING_CHOICES: Record<string, readonly { value: string; labels: LocalizedLabelSet }[]> = {
  SoundLanguageSetting: [
    { value: 'auto', labels: { ko: '자동', en: 'Automatic', zh: '自动' } },
    { value: 'en', labels: { ko: 'English', en: 'English', zh: 'English' } },
    { value: 'ko', labels: { ko: '한국어', en: '한국어', zh: '한국어' } },
    { value: 'zh-CHS', labels: { ko: '中文', en: '中文', zh: '中文' } },
  ],
};

export function stringChoicesFor(item: SettingItem): readonly { value: string; labels: LocalizedLabelSet }[] {
  return STRING_CHOICES[item.name] ?? [];
}

export function controlKind(item: SettingItem): SettingControlKind {
  if (item.options && optionLabels(item, 'ko').length) {
    const koLabels = optionLabels(item, 'ko');
    if (koLabels.length > 3) return 'select';
    const allSets = [item.options.ko, item.options.en, item.options.zh].filter(
      (list): list is string[] => Array.isArray(list) && list.length > 0,
    );
    const fitsSegmented = allSets.every((list) => {
      const maxLen = Math.max(...list.map((s) => s.trim().length));
      const totalLen = list.reduce((sum, s) => sum + s.trim().length, 0);
      return maxLen <= 14 && totalLen <= 28;
    });
    return fitsSegmented ? 'segmented' : 'select';
  }
  if (item.control === 'toggle' || (item.min === 0 && item.max === 1 && item.min !== null && item.max !== null)) {
    return 'switch';
  }
  if (STRING_CHOICES[item.name]) return 'string-select';
  if (item.min !== null && item.max !== null && Number.isFinite(item.min) && Number.isFinite(item.max)) {
    const step = item.step > 0 ? item.step : 1;
    const span = (item.max - item.min) / step;
    if (!item.displayUnit && Number.isInteger(item.min) && Number.isInteger(item.max) && step === 1 && span >= 2 && span <= 4) {
      return 'segmented';
    }
    return 'number';
  }
  return 'readonly';
}

export function displayUnitFor(item: SettingItem): string {
  return settingUnits(item).unit;
}

export function formatSettingValue(item: SettingItem, value: SettingValue, locale: Locale = activeLocale()): string {
  const kind = controlKind(item);
  if (kind === 'switch') {
    const numeric = Number(value);
    return numeric ? t('on') : t('off');
  }
  if (kind === 'string-select') {
    const choice = stringChoicesFor(item).find((entry) => entry.value === String(value));
    return choice ? localizedText(choice.labels, locale, String(value)) : String(value);
  }
  if (kind === 'readonly') return String(value);
  const numeric = Number(value);
  if (!Number.isFinite(numeric)) return String(value);
  if (item.zeroLabel && numeric === 0) {
    const zeroText = localizedText(item.zeroLabel, locale);
    if (zeroText) return zeroText;
  }
  if (kind === 'segmented' || kind === 'select') {
    const labels = optionLabels(item, locale);
    const min = item.min ?? 0;
    const step = item.step > 0 ? item.step : 1;
    const index = Math.round((numeric - min) / step);
    if (index >= 0 && index < labels.length) return labels[index];
    return formatNumber(numeric);
  }
  const { unit, display, sentinel } = settingUnits(item);
  if (sentinel(numeric)) return String(numeric);
  const formatted = formatNumber(display(numeric));
  if (!unit) return formatted;
  return unit === '%' ? `${formatted}%` : `${formatted} ${unit}`;
}

export function defaultValueOf(item: SettingItem): SettingValue {
  if (typeof item.default === 'number') {
    const min = item.min ?? item.default;
    const max = item.max ?? item.default;
    return Math.min(max, Math.max(min, item.default));
  }
  return String(item.default);
}

export function normalizeSettingValue(item: SettingItem, value: SettingValue): SettingValue {
  const kind = controlKind(item);
  if (kind === 'switch') {
    return Number(value) ? 1 : 0;
  }
  if (kind === 'string-select') {
    const choices = stringChoicesFor(item);
    return choices.some((choice) => choice.value === String(value)) ? String(value) : String(defaultValueOf(item));
  }
  if (kind === 'readonly') return defaultValueOf(item);
  const numeric = Number(value);
  if (!Number.isFinite(numeric)) return defaultValueOf(item);
  if (item.nonzeroMin && numeric > 0 && numeric < item.nonzeroMin) return item.nonzeroMin;
  const min = item.min ?? numeric;
  const max = item.max ?? numeric;
  return Math.min(max, Math.max(min, numeric));
}

function buildCatalog(fixture: SettingsCatalogFixture): SettingsCatalog {
  const itemByName: Record<string, SettingItem> = {};
  const categoryById: Record<string, SettingCategory> = {};
  const searchIndex: SettingsCatalog['searchIndex'] = [];
  const seen = new Set<string>();

  for (const item of fixture.items) itemByName[item.name] = item;
  for (const category of fixture.categories) {
    categoryById[category.id] = category;
    for (const group of category.groups) {
      for (const section of group.sections) {
        for (const name of section.items) {
          const item = itemByName[name];
          if (!item || seen.has(name)) continue;
          seen.add(name);
          searchIndex.push({ item, category, group, section });
        }
      }
    }
  }

  const visibleItemCount = fixture.items.filter((item) => !item.searchOnly && !item.detailParent).length;

  return {
    source: fixture.source,
    categories: fixture.categories,
    items: fixture.items,
    itemByName,
    categoryById,
    visibleItemCount,
    searchIndex,
  };
}

export const settingsCatalog: SettingsCatalog = buildCatalog(fixtureData as unknown as SettingsCatalogFixture);

export function vehicleCatalog(base: SettingsCatalog, brand: string, rayPedalControl: boolean) {
  const visible = base.items.filter((item) => !item.hiddenBrands?.includes(brand) ||
    (brand === 'hyundai' && rayPedalControl && ['LongTuningKpV', 'LongTuningKf', 'LongTuningKiV'].includes(item.name)));
  if (visible.length === base.items.length) return base;
  const names = new Set(visible.map((item) => item.name));
  const categories = base.categories.map((category) => ({
    ...category,
    groups: category.groups.map((group) => {
      const sections = group.sections.map((section) => ({
        ...section, items: section.items.filter((name) => names.has(name)),
      }));
      return { ...group, sections, count: groupVisibleCount({ ...group, sections }, base) };
    }),
  }));
  return buildCatalog({ source: base.source, items: visible, categories });
}

export function defaultValuesFor(catalog: SettingsCatalog = settingsCatalog): Record<string, SettingValue> {
  const out: Record<string, SettingValue> = {};
  for (const item of catalog.items) out[item.name] = defaultValueOf(item);
  return out;
}

const PREFERRED_FAVORITES = ['AutoTurnControl', 'CarrotVisionEnabled', 'ClusterNaviMapTheme', 'PathOffset'];

export function defaultFavoritesFor(catalog: SettingsCatalog = settingsCatalog): string[] {
  const preferred = PREFERRED_FAVORITES.filter((name) => Boolean(catalog.itemByName[name])).slice(0, 3);
  if (preferred.length) return preferred;
  return catalog.searchIndex.slice(0, 3).map((entry) => entry.item.name);
}

export function visibleSectionItems(section: SettingSection, catalog: SettingsCatalog): SettingItem[] {
  const out: SettingItem[] = [];
  for (const name of section.items) {
    const item = catalog.itemByName[name];
    if (!item || item.searchOnly || item.detailParent) continue;
    out.push(item);
  }
  return out;
}

// Each vehicle filter builds a new catalog. Index its links once for all visible rows.
const detailsByCatalog = new WeakMap<SettingsCatalog, Map<string, SettingItem[]>>();

export function detailItemsFor(parentName: string, catalog: SettingsCatalog): SettingItem[] {
  let index = detailsByCatalog.get(catalog);
  if (!index) {
    index = new Map();
    for (const item of catalog.items) {
      if (!item.detailParent || item.searchOnly) continue;
      const children = index.get(item.detailParent);
      if (children) children.push(item);
      else index.set(item.detailParent, [item]);
    }
    detailsByCatalog.set(catalog, index);
  }
  return index.get(parentName)?.slice() ?? [];
}

export function categoryVisibleCount(category: SettingCategory): number {
  return category.groups.reduce((total, group) => total + group.count, 0);
}

const initials = 'ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ';
const normalizeSearch = (text: string) => text.normalize('NFC').trim().toLowerCase();

// Korean keyboards can emit either compatibility or leading jamo.
function searchMatcher(needle: string) {
  const words = needle.split(/\s+/).map((word) => {
    const syllables = word.replace(/[ᄀ-ᄒ]/g, (char) => initials.charAt(char.charCodeAt(0) - 0x1100));
    return { word: syllables, initialsOnly: /^[ㄱ-ㅎ]+$/.test(syllables) };
  });
  return (fields: string[]) => {
    const text = fields.join(' ');
    let projection: string | undefined;
    return words.every(({ word, initialsOnly }) => {
      if (text.includes(word)) return true;
      if (!initialsOnly) return false;
      projection ??= text.replace(/[가-힣]/g, (char) => initials.charAt(Math.floor((char.charCodeAt(0) - 0xac00) / 588)));
      return projection.includes(word);
    });
  };
}

export function searchSettings(catalog: SettingsCatalog, query: string, locale: Locale): SettingSearchHit[] {
  const needle = normalizeSearch(query);
  if (!needle) return [];
  const matches = searchMatcher(needle);
  const key = localeKey(locale);
  const hits: SettingSearchHit[] = [];
  for (const entry of catalog.searchIndex) {
    const { item, category, group } = entry;
    const title = item.labels[key]?.title || item.labels.ko.title || item.name;
    const descr = item.labels[key]?.descr || item.labels.ko.descr || '';
    const titleLower = normalizeSearch(title);
    const descrLower = normalizeSearch(descr);
    const nameLower = normalizeSearch(item.name);
    const groupLower = normalizeSearch(localizedText(group.labels, locale));
    const categoryLower = normalizeSearch(localizedText(category.labels, locale));
    let score = -1;
    if (titleLower === needle) score = 0;
    else if (titleLower.startsWith(needle)) score = 1;
    else if (titleLower.includes(needle)) score = 2;
    else if (nameLower === needle) score = 2;
    else if (nameLower.includes(needle)) score = 3;
    else if (descrLower.includes(needle)) score = 4;
    else if (groupLower.includes(needle) || categoryLower.includes(needle)) score = 5;
    else if (matches([titleLower, nameLower, descrLower, groupLower, categoryLower])) score = 6;
    if (score >= 0) hits.push({ ...entry, score });
  }
  return hits.sort((a, b) => a.score - b.score || itemTitle(a.item, locale).localeCompare(itemTitle(b.item, locale)));
}

export function categoryMatches(catalog: SettingsCatalog, query: string, locale: Locale): SettingCategory[] {
  const needle = normalizeSearch(query);
  if (!needle) return catalog.categories;
  const matches = searchMatcher(needle);
  return catalog.categories.filter((category) =>
    matches([normalizeSearch(localizedText(category.labels, locale)), normalizeSearch(category.id)]),
  );
}

/** Value shown in the sheet's metadata line; uses the same localized formatting. */
export function defaultDisplay(item: SettingItem, locale: Locale = activeLocale()): string {
  return formatSettingValue(item, defaultValueOf(item), locale);
}

export function itemRangeLabel(item: SettingItem, locale: Locale = activeLocale()): string {
  if (item.min === null || item.max === null) return '—';
  return `${formatSettingValue(item, item.min, locale)} – ${formatSettingValue(item, item.max, locale)}`;
}

export function groupVisibleCount(group: SettingGroup, catalog: SettingsCatalog): number {
  return group.sections.reduce((total, section) => total + visibleSectionItems(section, catalog).length, 0);
}

function stableHash(seed: string): number {
  let hash = 2166136261;
  for (let i = 0; i < seed.length; i += 1) {
    hash ^= seed.charCodeAt(i);
    hash = Math.imul(hash, 16777619);
  }
  return Math.abs(hash);
}

/**
 * Produces deterministic preview popular-value distributions for the current
 * vehicle until the live backend `/api/settings/popular` endpoint is wired.
 */
export function popularValuesFor(item: SettingItem): PopularValueSummary {
  const kind = controlKind(item);
  if (kind === 'readonly') {
    return { updatedAt: '', topValues: [] };
  }

  const hash = stableHash(item.name);
  const candidates: SettingValue[] = [];
  const def = defaultValueOf(item);
  const pushUnique = (val: SettingValue) => {
    const norm = normalizeSettingValue(item, val);
    if (!candidates.some((entry) => String(entry) === String(norm))) {
      candidates.push(norm);
    }
  };

  if (kind === 'switch') {
    pushUnique(hash % 3 === 0 ? 0 : 1);
    pushUnique(hash % 3 === 0 ? 1 : 0);
  } else if (kind === 'string-select') {
    const choices = stringChoicesFor(item);
    for (const choice of choices.slice(0, 3)) pushUnique(choice.value);
  } else if (kind === 'segmented' || kind === 'select') {
    const min = item.min ?? 0;
    const max = item.max ?? min + Math.max(0, optionLabels(item, 'ko').length - 1);
    const step = item.step > 0 ? item.step : 1;
    const all: number[] = [];
    for (let v = min; v <= max && all.length < 8; v += step) all.push(v);
    if (all.length) {
      const topIdx = hash % all.length;
      pushUnique(all[topIdx]);
      pushUnique(def);
      for (const v of all) {
        if (candidates.length >= 3) break;
        pushUnique(v);
      }
    }
  } else {
    const step = item.step > 0 ? item.step : 1;
    const defNum = Number(def);
    const offset = ((hash % 3) - 1) * step * 2;
    pushUnique(defNum + offset);
    pushUnique(defNum);
    pushUnique(defNum + step * (offset >= 0 ? -1 : 1));
    if (candidates.length < 3) pushUnique(defNum + step * 2);
  }

  const baseCount = 120 + (hash % 290);
  const ratios = [1, 0.56, 0.24, 0.11];
  const topValues: PopularValueBucket[] = candidates.slice(0, 4).map((value, idx) => ({
    value,
    count: Math.max(4, Math.round(baseCount * (ratios[idx] ?? 0.1))),
  }));
  topValues.sort((a, b) => b.count - a.count);

  return {
    updatedAt: '2026-12-18 09:00',
    topValues,
  };
}

export { fixtureData };
export type { SettingItem, SettingCategory, SettingGroup, SettingSection, SettingValue };
