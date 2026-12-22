import type { SettingsSnapshot } from '@carrot/protocol';
import { settingUnitsFor } from '../../shared/lib/setting-units/index.ts';
import { LOCALES, type Locale } from '../../shared/lib/shell-copy/index.ts';
import { copy } from './labels.ts';
import { favoritesHref } from '../menus.ts';
export { favoritesHref };

type Item = SettingsSnapshot['items'][string];
type Link = { title: string; href: string };
type Row = Link & { detail: string };
type Page = {
  title: string;
  back?: Link;
  group?: string;
  count?: number;
  empty?: string;
  unavailable?: boolean;
  sections: { title: string; rows: Row[] }[];
  detail?: { name: string; description: string; current: string; default: string; range: string };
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

export function itemTitle(item: Pick<Item, 'title' | 'default' | 'display_unit'>, name: string, locale: Locale) {
  const title = item.title[lang(locale)].trim() || name;
  // Some catalog titles still end in the raw default. Never present it as the device value.
  // Legacy sound titles can show a nominal volume even when the default is automatic.
  if (item.display_unit === 'percent') return title.replace(/\s*\(\d+%\)$/, '') || name;
  const suffix = '(' + item.default + ')';
  return title.endsWith(suffix) ? title.slice(0, -suffix.length).trimEnd() || name : title;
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
    const code = value === 'zh-CHS' ? 'zh-Hans' : value;
    return LOCALES.find(lang => lang.id === code)?.name ?? value;
  }
  const item = snapshot.items[name];
  const key = lang(locale);
  const zero = value === 0 && zeroLabel(item, name, locale);
  if (zero) return zero;
  const step = item.unit && item.unit > 0 ? item.unit : 1;
  if (item.options) return item.options[key][(value - (item.min ?? 0)) / step] || String(value);
  if (item.control === 'toggle' || (item.min === 0 && item.max === 1)) {
    return value === 0 ? t.off : value === 1 ? t.on : String(value);
  }
  const units = settingUnits(item, snapshot.is_metric);
  if (!units.unit || units.sentinel(value)) return String(value);
  return units.display(value) + (units.unit === '%' ? '' : ' ') + units.unit;
}

function selection(snapshot: SettingsSnapshot, href: string, locale: Locale) {
  const [path, query] = href.split('?');
  const params = new URLSearchParams(query);
  const category = snapshot.categories.find(c => '/settings/' + c.id === path);
  const group = category?.groups.find(g => g.id === params.get('group'));
  const favorites = path + '?group=' + params.get('group') === favoritesHref;
  const requested = params.get('item');
  // Unstarring an item must not discard an in-progress edit.
  const name = requested && (favorites ? snapshot.favorites && catalogLinks(snapshot).has(requested)
    : group?.sections.some(s => s.items.includes(requested)) && snapshot.items[requested]) ? requested : undefined;
  const unavailable = (path !== '/settings' && !category) || (params.has('group') && !group && !favorites)
    || (favorites && !snapshot.favorites) || (!!requested && !name);
  const title = name ? itemTitle(snapshot.items[name], name, locale)
    : favorites ? copy[locale].favorites
    : group?.labels[lang(locale)] || category?.labels[lang(locale)] || copy[locale].settings;
  return { category, group, favorites, name, title, unavailable };
}

export function settingsTitle(snapshot: SettingsSnapshot, href: string, locale: Locale) {
  return selection(snapshot, href, locale).title;
}

function visible(item: Item, parent?: string) {
  return item && !item.search_only && (item.detail_parent ?? undefined) === parent;
}

export function visibleSettingsCount(snapshot: SettingsSnapshot) {
  return Object.values(snapshot.items).filter(item => visible(item)).length;
}

export function settingsPage(snapshot: SettingsSnapshot, href: string, locale: Locale, wide = false): Page {
  const { category, group, favorites, name, title, unavailable } = selection(snapshot, href, locale);
  const root = { title: copy[locale].settings, href: '/settings' };
  const folder = { title: copy[locale].favorites, href: favoritesHref };
  if (unavailable) {
    const back = category && group ? { title, href: groupHref(category.id, group.id) }
      : favorites && snapshot.favorites ? folder : root;
    return { title, back, unavailable, sections: [], empty: copy[locale].targetUnavailable };
  }
  // The wide layout previews the first group without adding a browser history entry.
  if (wide && !group && !favorites) {
    for (const c of category ? [category] : snapshot.categories) {
      const first = c.groups.find(g => g.count > 0);
      if (first) return settingsPage(snapshot, groupHref(c.id, first.id), locale);
    }
  }
  const key = lang(locale);
  const base = category && group ? groupHref(category.id, group.id) : favoritesHref;
  const row = (id: string) => ({
    title: itemTitle(snapshot.items[id], id, locale), href: itemHref(base, id),
    detail: settingValue(snapshot, id, locale, snapshot.values[id]),
  });
  if (!name) {
    if (group) {
      const sections = group.sections.map(s => ({
        title: s.labels?.[key] || '', rows: s.items.filter(id => visible(snapshot.items[id])).map(row),
      }));
      return { title, group: base, count: group.count, back: root, sections: sections.filter(s => s.rows.length) };
    }
    const known = !category && snapshot.favorites && catalogLinks(snapshot);
    const ids = known ? [...new Set(snapshot.favorites)].filter(id => known.has(id)) : [];
    if (favorites) {
      return {
        title, group: base, count: ids.length, back: root, sections: ids.length ? [{ title: '', rows: ids.map(row) }] : [],
        empty: snapshot.can_customize ? copy[locale].emptyFavorites : undefined,
      };
    }
    const sections = (category ? [category] : snapshot.categories).map(c => ({
      title: category ? '' : c.labels[key] || c.id,
      rows: c.groups.filter(g => g.count > 0).map(g => ({
        title: g.labels[key] || g.id, detail: String(g.count), href: groupHref(c.id, g.id),
      })),
    }));
    if (known) sections.unshift({ title: '', rows: [{ ...folder, detail: String(ids.length) }] });
    return { title, back: category ? root : undefined, sections: sections.filter(s => s.rows.length) };
  }

  const item = snapshot.items[name];
  const ids = group?.sections.flatMap(s => s.items) ?? [];
  const parent = item.detail_parent;
  const back = !group ? folder : parent && ids.includes(parent) && snapshot.items[parent]
    ? row(parent) : { title: group.labels[key] || group.id, href: base };
  const children = ids.filter(id => visible(snapshot.items[id], name)).map(row);
  return {
    title, group: base, back, sections: children.length ? [{ title: copy[locale].children, rows: children }] : [],
    detail: {
      name, description: item.description[key], current: settingValue(snapshot, name, locale, snapshot.values[name]),
      default: settingValue(snapshot, name, locale, item.default),
      range: item.min == null || item.max == null ? '—'
        : [item.min, item.max].map(value => settingValue(snapshot, name, locale, value)).join(' – '),
    },
  };
}

const normalize = (s: string) => s.toLowerCase().replace(/[\s·]/g, '');

export function searchSettings(snapshot: SettingsSnapshot, query: string, locale: Locale): Row[] {
  const terms = query.trim().split(/\s+/).map(normalize).filter(Boolean);
  if (!terms.length) return [];
  const key = lang(locale);
  const direct: Row[] = [];
  const related: Row[] = [];
  for (const category of snapshot.categories) {
    for (const group of category.groups) {
      const base = groupHref(category.id, group.id);
      for (const section of group.sections) {
        for (const name of section.items) {
          const item = snapshot.items[name];
          if (!item) continue;
          const title = itemTitle(item, name, locale);
          const parent = item.detail_parent;
          const parentTitle = parent && snapshot.items[parent] && itemTitle(snapshot.items[parent], parent, locale);
          const detail = [category.labels[key], group.labels[key], section.labels?.[key], parentTitle].filter(Boolean).join(' · ');
          const primary = normalize(name + ' ' + title);
          const secondary = normalize([detail, parent, item.description[key]].join(' '));
          if (!terms.every(term => primary.includes(term) || secondary.includes(term))) continue;
          const hits = terms.every(term => primary.includes(term)) ? direct : related;
          hits.push({ title, detail, href: itemHref(base, name) });
        }
      }
    }
  }
  return direct.concat(related);
}
