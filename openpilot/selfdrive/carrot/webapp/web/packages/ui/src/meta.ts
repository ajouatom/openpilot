import {
  actionMenuMeta,
  badgeMeta,
  buttonMeta,
  checkboxMeta,
  dialogMeta,
  iconButtonMeta,
  mediaControlsMeta,
  numberFieldMeta,
  progressBarMeta,
  radioMeta,
  searchFieldMeta,
  segmentedControlMeta,
  selectFieldMeta,
  slidingIndicatorMeta,
  skeletonMeta,
  skipLinkMeta,
  spinnerMeta,
  switchMeta,
  tabsMeta,
  toastMeta,
  tooltipMeta,
} from './index';

/**
 * Metadata source for gallery/docs generation. Status values follow the
 * Primer-inspired lifecycle: alpha (API may change), ready (stable contract),
 * deprecated (avoid; migration documented).
 */
export const UI_COMPONENT_META = [
  { ...buttonMeta, slug: 'button' },
  { ...iconButtonMeta, slug: 'icon-button' },
  { ...switchMeta, slug: 'switch' },
  { ...checkboxMeta, slug: 'checkbox' },
  { ...radioMeta, slug: 'radio' },
  { ...segmentedControlMeta, slug: 'segmented' },
  { ...numberFieldMeta, slug: 'number-field' },
  { ...searchFieldMeta, slug: 'search-field' },
  { ...selectFieldMeta, slug: 'select' },
  { ...actionMenuMeta, slug: 'dropdown' },
  { ...dialogMeta, slug: 'dialog' },
  { ...badgeMeta, slug: 'badge' },
  { ...spinnerMeta, slug: 'spinner' },
  { ...skeletonMeta, slug: 'skeleton' },
  { ...toastMeta, slug: 'toast' },
  { ...tooltipMeta, slug: 'tooltip' },
  { ...tabsMeta, slug: 'tabs' },
  { ...progressBarMeta, slug: 'progress' },
  { ...mediaControlsMeta, slug: 'media-controls' },
  { ...slidingIndicatorMeta, slug: 'sliding-indicator' },
  { ...skipLinkMeta, slug: 'skip-link' },
] as const;

export type UiComponentMeta = (typeof UI_COMPONENT_META)[number];
