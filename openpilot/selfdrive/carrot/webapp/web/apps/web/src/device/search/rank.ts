import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '../../shared/lib/shell-copy/index.ts';
import { catalogLinks, itemTitle, settingValue } from '../settings/queries.ts';

export type Result = { href: string; title: string; detail?: string; value?: string };
export type Entry = Result & { terms?: readonly string[] };

const normalize = (text: string) => text.normalize('NFC').trim().toLowerCase();
// A name typed without its spaces is still the same name.
const joined = (text: string) => normalize(text).replace(/[\s·]/g, '');
const lang = (locale: Locale) => locale === 'zh-Hans' ? 'zh' : locale;

/** Prepare the text of a list once, then answer any number of queries in rank order. */
export function createIndex(entries: readonly Entry[]) {
  const index = entries.map(entry => ({
    entry, title: normalize(entry.title),
    text: normalize([entry.title, entry.detail, entry.value, ...(entry.terms ?? [])].join(' ')) + ' ' + joined(entry.title),
  }));
  return (query: string, exclude?: ReadonlySet<Entry>): Entry[] => {
    const needle = normalize(query);
    if (!needle) return [];
    const words = needle.split(/\s+/);
    const ranks: Entry[][] = [[], [], [], []];
    for (const { entry, title, text } of index) {
      if (exclude?.has(entry) || !words.every(word => text.includes(word))) continue;
      ranks[title === needle ? 0 : title.startsWith(needle) ? 1 : title.includes(needle) ? 2 : 3].push(entry);
    }
    return ranks.flat();
  };
}

const initials = 'ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ';

// Korean keyboards can emit either compatibility or leading jamo.
function matcher(needle: string) {
  const words = needle.split(/\s+/).map(word => {
    const text = word.replace(/[ᄀ-ᄒ]/g, char => initials.charAt(char.charCodeAt(0) - 0x1100));
    return { text, initialsOnly: /^[ㄱ-ㅎ]+$/.test(text) };
  });
  return (fields: string[]) => {
    const text = fields.join(' ');
    let projection: string | undefined;
    return words.every(word => {
      if (text.includes(word.text)) return true;
      if (!word.initialsOnly) return false;
      projection ??= text.replace(/[가-힣]/g, char => initials.charAt(Math.floor((char.charCodeAt(0) - 0xac00) / 588)));
      return projection.includes(word.text);
    });
  };
}

/** Whole categories first, then the groups inside them. */
export function categoryIndex(snapshot: SettingsSnapshot, locale: Locale, count: (n: number) => string) {
  const key = lang(locale);
  const roots = snapshot.categories.flatMap(category => {
    const groups = category.groups.filter(group => group.count > 0);
    const title = category.labels[key] || category.id;
    return groups.length ? [{
      text: normalize(title + ' ' + category.id),
      entry: { title, href: '/settings/' + category.id + '?group=' + groups[0].id,
        value: count(groups.reduce((total, group) => total + group.count, 0)) },
    }] : [];
  });
  const groups = createIndex(snapshot.categories.flatMap(category => category.groups.filter(group => group.count > 0)
    .map(group => ({
      title: group.labels[key] || group.id, detail: category.labels[key] || category.id,
      href: '/settings/' + category.id + '?group=' + group.id, terms: [group.id],
    }))));
  return (query: string): Result[] => {
    const needle = normalize(query);
    if (!needle) return [];
    const matches = matcher(needle);
    return [...roots.filter(root => matches([root.text])).map(root => root.entry), ...groups(query)];
  };
}

/** Titles and keys first, then descriptions, then the values on screen. */
export function settingIndex(snapshot: SettingsSnapshot, locale: Locale) {
  const key = lang(locale);
  const seen = new Set<string>();
  const links = catalogLinks(snapshot);
  const rows = snapshot.categories.flatMap(category => category.groups.flatMap(group =>
    group.sections.flatMap(section => section.items).flatMap(name => {
      const href = links.get(name);
      if (!href || seen.has(name)) return [];
      seen.add(name);
      const item = snapshot.items[name];
      const labels = [category.labels[key] || category.id, group.labels[key] || group.id];
      const title = itemTitle(item, name, locale);
      const entry: Entry = {
        title, href, detail: labels.join(' › '), value: settingValue(snapshot, name, locale, snapshot.values[name]),
      };
      return [{ entry, title: normalize(title), name: normalize(name), description: normalize(item.description[key] ?? ''),
        place: normalize(labels.join(' ')) + ' ' + joined(title) }];
    })));
  const values = createIndex(rows.map(row => row.entry));
  return (query: string): Result[] => {
    const needle = normalize(query);
    if (!needle) return [];
    const matches = matcher(needle);
    const hits = rows.flatMap(({ entry, title, name, description, place }) => {
      const score = title === needle ? 0 : title.startsWith(needle) ? 1 : title.includes(needle) || name === needle ? 2
        : name.includes(needle) ? 3 : description.includes(needle) ? 4 : place.includes(needle) ? 5
        : matches([title, name, description, place]) ? 6 : -1;
      return score < 0 ? [] : [{ entry, score }];
    }).sort((a, b) => a.score - b.score || a.entry.title.localeCompare(b.entry.title)).map(hit => hit.entry);
    return [...hits, ...values(query, new Set(hits))];
  };
}
