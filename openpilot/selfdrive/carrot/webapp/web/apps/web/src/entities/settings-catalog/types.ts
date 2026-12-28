export type SettingValue = number | string; // numeric params and one string language param

export interface LocalizedLabelSet {
  ko: string | null;
  en: string | null;
  zh: string | null;
}

export interface LocalizedItemCopy {
  title: string;
  descr: string;
}

export interface LocalizedOptionArrays {
  ko: string[];
  en: string[];
  zh: string[];
}

export interface SettingItem {
  name: string;
  group: string;
  labels: {
    ko: LocalizedItemCopy;
    en: LocalizedItemCopy;
    zh: LocalizedItemCopy;
  };
  min: number | null;
  max: number | null;
  default: SettingValue;
  /** Raw param granularity (`unit` in carrot_settings.json) used as stepper step. */
  step: number;
  displayUnit: string | null;
  control: 'toggle' | 'select' | 'slider' | null;
  options: LocalizedOptionArrays | null;
  risk: 'high' | 'medium' | null;
  related: string[];
  detailParent: string | null;
  detailSection: string | null;
  searchOnly: boolean;
  zeroLabel: LocalizedLabelSet | null;
  nonzeroMin?: number;
  unitSentinels?: number[];
  hiddenBrands?: string[];
  guide?: Partial<Record<'ko' | 'en' | 'zh', Record<string, string>>>;
}

export interface SettingSection {
  id: string;
  labels: LocalizedLabelSet | null;
  items: string[];
}

export interface SettingGroup {
  id: string;
  labels: LocalizedLabelSet;
  /** Server-compatible visible count (excludes detail children and search-only items). */
  count: number;
  sections: SettingSection[];
}

export interface SettingCategory {
  id: string;
  labels: LocalizedLabelSet;
  groups: SettingGroup[];
}

export interface SettingsFixtureSource {
  file: string;
  sha256: string;
  commit: string | null;
}

export interface SettingsCatalogFixture {
  source: SettingsFixtureSource;
  categories: SettingCategory[];
  items: SettingItem[];
}

export interface SettingSearchHit {
  item: SettingItem;
  category: SettingCategory;
  group: SettingGroup;
  section: SettingSection;
  score: number;
}

export interface SettingsCatalog extends SettingsCatalogFixture {
  itemByName: Record<string, SettingItem>;
  categoryById: Record<string, SettingCategory>;
  /** Items rendered as primary rows (excludes detail children and search-only items). */
  visibleItemCount: number;
  searchIndex: { item: SettingItem; category: SettingCategory; group: SettingGroup; section: SettingSection }[];
}

export interface SettingsSnapshot {
  catalog: SettingsCatalog;
  values: Record<string, SettingValue>;
  favorites: string[];
}

export type SettingControlKind = 'switch' | 'segmented' | 'select' | 'string-select' | 'number' | 'readonly';

export type SettingChangeSource = 'web_ui' | 'popular' | 'reset_defaults' | 'undo' | 'profile' | 'device' | 'restore';

export interface SettingProfile {
  id: string;
  name: string;
  /** Epoch seconds. */
  updatedAt: number;
  values: Record<string, SettingValue>;
}

export interface SettingChangeRecord {
  hash?: string;
  prev_hash?: string;
  id: string;
  name: string;
  previous: SettingValue;
  next: SettingValue;
  /** Epoch seconds (matches legacy change_history.js). */
  ts: number;
  source: SettingChangeSource;
}

export interface PopularValueBucket {
  value: SettingValue;
  count: number;
}

export interface PopularValueSummary {
  updatedAt: string;
  topValues: PopularValueBucket[];
}
