import type { SettingsSnapshot } from '@carrot/protocol';
import { settingUnitsFor } from '../../shared/lib/setting-units/index.ts';
import { LOCALES, type Locale } from '../../shared/lib/shell-copy/index.ts';
import { copy } from './labels.ts';
import { favoritesHref, modifiedHref } from '../menus.ts';
export { favoritesHref, modifiedHref };

type Item = SettingsSnapshot['items'][string];
type Link = { title: string; href: string };
type SettingLink = Link & { name: string };
type Row = Link & { detail?: string; name?: string; hint?: string; children?: SettingLink[] };
type Page = {
  title: string;
  back?: Link;
  group?: string;
  count?: number;
  empty?: string;
  unavailable?: boolean;
  sections: { title: string; count?: number; rows: Row[] }[];
  detail?: { name: string; default: string; range: string };
};

const lang = (locale: Locale) => locale === 'zh-Hans' ? 'zh' : locale;
const groupHref = (category: string, group: string) => '/settings/' + category + '?group=' + group;
const itemHref = (href: string, name: string) => href + '&item=' + name;

export function catalogLinks(snapshot: SettingsSnapshot) {
  const links = new Map<string, string>();
  for (const category of snapshot.categories) {
    for (const group of category.groups) {
      for (const section of group.sections) {
        for (const name of section.items) {
          if (Object.hasOwn(snapshot.items, name) && !links.has(name))
            links.set(name, itemHref(groupHref(category.id, group.id), name));
        }
      }
    }
  }
  return links;
}

export function itemTitle(item: Pick<Item, 'title' | 'default'>, name: string, locale: Locale) {
  const title = item.title[lang(locale)].trim() || name;
  // Some catalog titles still end in the raw default. Never present it as the device value.
  const suffix = '(' + item.default + ')';
  return title.endsWith(suffix) ? title.slice(0, -suffix.length).trimEnd() || name : title;
}

/** Show numbered choices written into one sentence as separate lines. */
export function descriptionLines(item: Pick<Item, 'description'>, locale: Locale) {
  const text = item.description[lang(locale)].trim();
  if (!/(?:^|\s)0:\s/.test(text) || !/\s1:\s/.test(text)) return text ? [text] : [];
  return text.split(/\s+(?=\d+:\s)/).map(line => line.trim()).filter(Boolean);
}

/** What each number means, for a setting whose text has one "0: ..." line for every value. */
export function valueGuide(item: Item, locale: Locale) {
  const { min, max } = item;
  if (item.options || min == null || max == null) return;
  const lines = item.description[lang(locale)].trim().split(/\r?\n/).map(line => /^\s*(-?\d+)\s*[:：]\s*(\S.*)$/.exec(line));
  const first = lines.findIndex(Boolean);
  const guide = first < 0 ? [] : lines.slice(first, first + max - min + 1);
  if (guide.length === max - min + 1 && guide.every((line, i) => line?.[1] === String(min + i))) return guide.map(line => line![2]);
}

/** The catalog only says this in prose. */
export function needsRestart(item: Pick<Item, 'description'>) {
  return /(?:reboot|restart) required|restart the vehicle/i.test(item.description.en);
}

/** Every mode but 0 limits what the driver monitor does. Ask before turning one on. */
export const limitsMonitoring = (name: string, value: number | string) => name === 'DriverMonitoringMode' && value !== 0;

export const usesModelSettings = (name: string) => name === 'ShareData' || name.startsWith('Onnx');

export function relatedSettings(snapshot: SettingsSnapshot, name: string, locale: Locale): SettingLink[] {
  const links = catalogLinks(snapshot);
  return (snapshot.items[name].related ?? []).flatMap(id => {
    const href = id !== name && links.get(id);
    return href ? [{ name: id, title: itemTitle(snapshot.items[id], id, locale), href }] : [];
  });
}

/** The setting whose window the address opens. */
export const settingOf = (href: string) => new URLSearchParams(href.split('?')[1]).get('item') ?? undefined;

/** The page under a setting's own window. */
export const listOf = (href: string) => href.replace(/[?&]item=[^&]*/, '');

export function profileOf(href: string) {
  const [path, query] = href.split('?');
  return path === '/settings' ? new URLSearchParams(query).get('profile') ?? undefined : undefined;
}

export const profileHref = (id: string) => '/settings?profile=' + id;

/** Group any set of settings by the catalog, in catalog order. */
export function groupedNames(snapshot: SettingsSnapshot, names: Iterable<string>, locale: Locale) {
  const wanted = new Set(names);
  const key = lang(locale);
  return snapshot.categories.flatMap(category => category.groups.flatMap(group => {
    const found = group.sections.flatMap(section => section.items).filter(name => wanted.delete(name));
    const title = [category.labels[key] || category.id, group.labels[key] || group.id].join(' · ');
    return found.length ? [{ title, names: found }] : [];
  }));
}

export function zeroLabel(item: Item, name: string, locale: Locale) {
  // Older catalogs only describe the brightness sensor's automatic mode in prose.
  return item.zero_label?.[lang(locale)] || (name === 'ShowCustomBrightness' ? copy[locale].auto : undefined);
}

export function settingUnits(item: Item, metric: SettingsSnapshot['is_metric']) {
  return settingUnitsFor({
    min: item.min, max: item.max, step: item.unit && item.unit > 0 ? item.unit : 1,
    displayUnit: item.display_unit, unitSentinels: item.unit_sentinels,
  }, metric);
}

export function settingValue(
  snapshot: SettingsSnapshot, name: string, locale: Locale, value: number | string | undefined,
): string {
  const t = copy[locale];
  if (value == null || value === '') return t.unavailable;
  if (typeof value === 'string') {
    if (name !== 'SoundLanguageSetting') return value;
    if (value === 'auto') return t.auto;
    if (value === 'zh-CHS' || value === 'zh-Hans') return '中文';
    return LOCALES.find(lang => lang.id === value)?.name ?? value;
  }
  const item = snapshot.items[name];
  const key = lang(locale);
  const zero = value === 0 && zeroLabel(item, name, locale);
  if (zero) return zero;
  const step = item.unit && item.unit > 0 ? item.unit : 1;
  if (item.options) return item.options[key][(value - (item.min ?? 0)) / step] || String(value);
  const meaning = valueGuide(item, locale)?.[value - (item.min ?? 0)];
  if (meaning) return value + ' · ' + meaning;
  if (item.control === 'toggle' || (item.min === 0 && item.max === 1)) {
    return value === 0 ? t.off : value === 1 ? t.on : String(value);
  }
  return measured(snapshot, item, value, locale);
}

function measured(snapshot: SettingsSnapshot, item: Item, value: number, locale: Locale) {
  const units = settingUnits(item, snapshot.is_metric);
  if (units.sentinel(value)) return String(value);
  const text = units.display(value).toLocaleString(locale);
  return !units.unit ? text : text + (units.unit === '%' ? '' : ' ') + units.unit;
}

function selection(snapshot: SettingsSnapshot, href: string, locale: Locale) {
  const [path, query] = href.split('?');
  const params = new URLSearchParams(query);
  const category = snapshot.categories.find(c => '/settings/' + c.id === path);
  const group = category?.groups.find(g => g.id === params.get('group'));
  const favorites = path + '?group=' + params.get('group') === favoritesHref;
  const modified = path + '?group=' + params.get('group') === modifiedHref;
  const requested = params.get('item');
  // A related setting opens over the current list, whichever group it belongs to.
  const name = requested && catalogLinks(snapshot).has(requested) ? requested : undefined;
  const unavailable = (path !== '/settings' && !category) || (params.has('group') && !group && !favorites && !modified)
    || (favorites && !snapshot.favorites) || (!!requested && !name);
  const title = name ? itemTitle(snapshot.items[name], name, locale)
    : favorites ? copy[locale].favorites
    : modified ? copy[locale].modified
    : group?.labels[lang(locale)] || category?.labels[lang(locale)] || copy[locale].settings;
  return { category, group, favorites, modified, name, title, unavailable };
}

export function settingsTitle(snapshot: SettingsSnapshot, href: string, locale: Locale) {
  const list = listOf(href);
  if (profileOf(href)) {
    const name = new URLSearchParams(href.split('?')[1]).get('item');
    return name && Object.hasOwn(snapshot.items, name) ? itemTitle(snapshot.items[name], name, locale) : copy[locale].profile;
  }
  // Leaving a window returns to the page under it, which has its own title.
  if (list !== href && selection(snapshot, href, locale).unavailable) return selection(snapshot, list, locale).title;
  return selection(snapshot, href, locale).title;
}

export function visible(item: Item, parent?: string) {
  return item && !item.search_only && (item.detail_parent ?? undefined) === parent;
}

export function visibleSettingsCount(snapshot: SettingsSnapshot) {
  return Object.values(snapshot.items).filter(item => visible(item)).length;
}

function childLinks(snapshot: SettingsSnapshot, links: Map<string, string>, locale: Locale) {
  const children = new Map<string, SettingLink[]>();
  for (const [name, href] of links) {
    const item = snapshot.items[name];
    const parent = item.detail_parent;
    if (!parent || parent === name || item.search_only || !links.has(parent)) continue;
    const rows = children.get(parent) ?? [];
    rows.push({ name, title: itemTitle(item, name, locale), href });
    children.set(parent, rows);
  }
  return children;
}

export function settingsPage(snapshot: SettingsSnapshot, href: string, locale: Locale, wide = false): Page {
  const { category, group, favorites, modified, name, title, unavailable } = selection(snapshot, href, locale);
  const t = copy[locale];
  const root = { title: t.settings, href: '/settings' };
  if (unavailable) return { title, back: root, unavailable, sections: [], empty: t.targetUnavailable };
  // The wide layout previews the first group without adding a browser history entry.
  if (wide && !group && !favorites && !modified) {
    for (const c of category ? [category] : snapshot.categories) {
      const first = c.groups.find(g => g.count > 0);
      if (first) return settingsPage(snapshot, groupHref(c.id, first.id), locale);
    }
  }
  const key = lang(locale);
  const base = category && group ? groupHref(category.id, group.id) : favorites ? favoritesHref : modified ? modifiedHref : undefined;
  if (name) return { title, group: base, back: root, sections: [], detail: settingDetail(snapshot, name, locale) };
  const links = catalogLinks(snapshot);
  const children = childLinks(snapshot, links, locale);
  const row = (id: string): Row => ({
    name: id, title: itemTitle(snapshot.items[id], id, locale), href: itemHref(base!, id), children: children.get(id),
    hint: modified ? t.defaultHint.replace('{value}', () => settingValue(snapshot, id, locale, snapshot.items[id].default)) : undefined,
  });
  if (group) {
    const sections = group.sections.map(s => ({
      title: s.labels?.[key] || '', rows: s.items.filter(id => links.has(id) && visible(snapshot.items[id])).map(row),
    }));
    return { title, group: base, count: group.count, back: root, sections: sections.filter(s => s.rows.length) };
  }
  const known = snapshot.favorites && [...new Set(snapshot.favorites)].filter(id => links.has(id) && !snapshot.items[id].search_only);
  if (favorites || modified) {
    const ids = favorites ? known ?? []
      : [...links.keys()].filter(id => snapshot.values[id] !== undefined && snapshot.values[id] !== snapshot.items[id].default);
    return {
      title, group: base, count: ids.length, back: root,
      sections: groupedNames(snapshot, ids, locale).map(section =>
        ({ title: section.title, count: section.names.length, rows: section.names.map(row) })),
      empty: modified ? t.emptyModified : snapshot.can_customize ? t.emptyFavorites : undefined,
    };
  }
  const sections = (category ? [category] : snapshot.categories).map(c => ({
    title: category ? '' : c.labels[key] || c.id,
    rows: c.groups.filter(g => g.count > 0).map(g => ({
      title: g.labels[key] || g.id, detail: String(g.count), href: groupHref(c.id, g.id),
    })),
  }));
  if (known) sections.unshift({ title: '', rows: [{ title: t.favorites, href: favoritesHref, detail: String(known.length) }] });
  return { title, back: category ? root : undefined, sections: sections.filter(s => s.rows.length) };
}

function settingDetail(snapshot: SettingsSnapshot, name: string, locale: Locale) {
  const item = snapshot.items[name];
  return {
    name, default: settingValue(snapshot, name, locale, item.default),
    range: item.min == null || item.max == null ? '—'
      : [item.min, item.max].map(value => (value === 0 && zeroLabel(item, name, locale)) || valueGuide(item, locale)
        ? measured(snapshot, item, value, locale) : settingValue(snapshot, name, locale, value)).join(' – '),
  };
}

const normalize = (s: string) => s.toLowerCase().replace(/[\s·]/g, '');

export function searchSettings(snapshot: SettingsSnapshot, query: string, locale: Locale): Row[] {
  const terms = query.trim().split(/\s+/).map(normalize).filter(Boolean);
  if (!terms.length) return [];
  const key = lang(locale);
  const direct: Row[] = [];
  const related: Row[] = [];
  const links = catalogLinks(snapshot);
  const children = childLinks(snapshot, links, locale);
  const seen = new Set<string>();
  for (const category of snapshot.categories) {
    for (const group of category.groups) {
      const base = groupHref(category.id, group.id);
      for (const section of group.sections) {
        for (const name of section.items) {
          const item = snapshot.items[name];
          if (seen.has(name) || !links.has(name)) continue;
          const title = itemTitle(item, name, locale);
          const parent = item.detail_parent;
          const parentTitle = parent && links.has(parent) && !snapshot.items[parent].search_only
            && itemTitle(snapshot.items[parent], parent, locale);
          const detail = [category.labels[key], group.labels[key], section.labels?.[key], parentTitle].filter(Boolean).join(' · ');
          const primary = normalize(name + ' ' + title);
          const secondary = normalize([detail, parent, item.description[key]].join(' '));
          if (!terms.every(term => primary.includes(term) || secondary.includes(term))) continue;
          const hits = terms.every(term => primary.includes(term)) ? direct : related;
          seen.add(name);
          hits.push({ name, title, detail, href: itemHref(base, name), children: children.get(name) });
        }
      }
    }
  }
  return direct.concat(related);
}
