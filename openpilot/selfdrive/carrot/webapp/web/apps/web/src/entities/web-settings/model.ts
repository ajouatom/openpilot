import type {
  DisplayMode,
  DriveContentId,
  DriveLayoutMode,
  DriveLayoutSettings,
  DriveOrientation,
  OrientationLayout,
  ReplayTab,
  WebSettingsState,
} from './types';

export const DRIVE_CONTENT_IDS: readonly DriveContentId[] = ['vision', 'navigation', 'mapbox', 'drive_insights'];
export const DRIVE_LAYOUT_MODES: readonly DriveLayoutMode[] = ['split', 'area_1', 'area_2'];
export const DISPLAY_MODES: readonly DisplayMode[] = ['fit', 'normal', 'crop'];
export const REPLAY_TABS: readonly ReplayTab[] = ['events', 'graphs', 'sensors', 'advanced'];
export const RATIO_MIN = 0.3;
export const RATIO_MAX = 0.7;
export const RATIO_STEP = 0.05;

export const DEFAULT_LAYOUTS: Record<DriveOrientation, OrientationLayout> = {
  // Matches the legacy web_settings defaults: fresh installs show area 1
  // (Carrot Vision) full screen in both orientations, with Carrot Navi waiting
  // in area 2 for split modes. Split ratios default to 70% horizontal, 50% vertical.
  horizontal: { mode: 'area_1', area1: 'vision', area2: 'navigation', ratio: 0.7 },
  vertical: { mode: 'area_1', area1: 'vision', area2: 'navigation', ratio: 0.5 },
};

export const DEFAULT_WEB_SETTINGS: WebSettingsState = {
  layouts: {
    horizontal: { ...DEFAULT_LAYOUTS.horizontal },
    vertical: { ...DEFAULT_LAYOUTS.vertical },
  },
  displayMode: 'normal',
  hudVisible: true,
  soundEnabled: false,
  replayHudVisible: false,
  replayTab: 'events',
};

function isRecord(value: unknown): value is Record<string, unknown> {
  return Boolean(value) && typeof value === 'object';
}

export function isDriveContentId(value: unknown): value is DriveContentId {
  return typeof value === 'string' && (DRIVE_CONTENT_IDS as readonly string[]).includes(value);
}

export function isDriveLayoutMode(value: unknown): value is DriveLayoutMode {
  return typeof value === 'string' && (DRIVE_LAYOUT_MODES as readonly string[]).includes(value);
}

export function isDisplayMode(value: unknown): value is DisplayMode {
  return typeof value === 'string' && (DISPLAY_MODES as readonly string[]).includes(value);
}

export function isReplayTab(value: unknown): value is ReplayTab {
  return typeof value === 'string' && (REPLAY_TABS as readonly string[]).includes(value);
}

export function normalizeRatio(value: unknown, fallback: number): number {
  const numeric = typeof value === 'number' ? value : Number(value);
  if (!Number.isFinite(numeric)) return fallback;
  const clamped = Math.min(RATIO_MAX, Math.max(RATIO_MIN, numeric));
  const stepped = Math.round(clamped / RATIO_STEP) * RATIO_STEP;
  return Number(Math.min(RATIO_MAX, Math.max(RATIO_MIN, stepped)).toFixed(2));
}

export function stepRatio(ratio: number, direction: 1 | -1): number {
  return normalizeRatio(ratio + direction * RATIO_STEP, ratio);
}

/**
 * Keeps the two areas on distinct content ids. When a requested id is already
 * used by the other area, the two areas swap so the selection is never lost.
 */
function resolveContents(
  requestedArea1: unknown,
  requestedArea2: unknown,
  fallback: OrientationLayout,
): { area1: DriveContentId; area2: DriveContentId } {
  const area1 = isDriveContentId(requestedArea1) && requestedArea1 !== 'mapbox' ? requestedArea1 : fallback.area1;
  let area2 = isDriveContentId(requestedArea2) ? requestedArea2 : fallback.area2;
  if (area1 === area2) {
    const alternative = DRIVE_CONTENT_IDS.find((id) => id !== area1);
    area2 = alternative ?? fallback.area2;
  }
  return { area1, area2 };
}

export function normalizeLayout(raw: unknown, fallback: OrientationLayout): OrientationLayout {
  const source = isRecord(raw) ? raw : {};
  const contents = resolveContents(source.area1, source.area2, fallback);
  return {
    mode: isDriveLayoutMode(source.mode) ? source.mode : fallback.mode,
    area1: contents.area1,
    area2: contents.area2,
    ratio: normalizeRatio(source.ratio, fallback.ratio),
  };
}

export function normalizeWebSettings(raw: unknown): WebSettingsState {
  const source = isRecord(raw) ? raw : {};
  const layouts = isRecord(source.layouts) ? source.layouts : {};
  return {
    layouts: {
      horizontal: normalizeLayout(layouts.horizontal, DEFAULT_LAYOUTS.horizontal),
      vertical: normalizeLayout(layouts.vertical, DEFAULT_LAYOUTS.vertical),
    },
    displayMode: isDisplayMode(source.displayMode) ? source.displayMode : DEFAULT_WEB_SETTINGS.displayMode,
    hudVisible: typeof source.hudVisible === 'boolean' ? source.hudVisible : DEFAULT_WEB_SETTINGS.hudVisible,
    soundEnabled: typeof source.soundEnabled === 'boolean' ? source.soundEnabled : DEFAULT_WEB_SETTINGS.soundEnabled,
    replayHudVisible:
      typeof source.replayHudVisible === 'boolean'
        ? source.replayHudVisible
        : DEFAULT_WEB_SETTINGS.replayHudVisible,
    replayTab: isReplayTab(source.replayTab) ? source.replayTab : DEFAULT_WEB_SETTINGS.replayTab,
  };
}

export function nextDisplayMode(mode: DisplayMode): DisplayMode {
  const index = DISPLAY_MODES.indexOf(mode);
  return DISPLAY_MODES[(index + 1) % DISPLAY_MODES.length] ?? 'normal';
}

export function nextReplayTab(tab: ReplayTab): ReplayTab {
  const index = REPLAY_TABS.indexOf(tab);
  return REPLAY_TABS[(index + 1) % REPLAY_TABS.length] ?? 'events';
}

export function orientationForSize(width: number, height: number): DriveOrientation {
  return width >= height ? 'horizontal' : 'vertical';
}

export function isDefaultLayout(layout: OrientationLayout, fallback: OrientationLayout): boolean {
  return (
    layout.mode === fallback.mode &&
    layout.area1 === fallback.area1 &&
    layout.area2 === fallback.area2 &&
    layout.ratio === fallback.ratio
  );
}

export function isDefaultLayouts(state: DriveLayoutSettings): boolean {
  return (
    isDefaultLayout(state.layouts.horizontal, DEFAULT_LAYOUTS.horizontal) &&
    isDefaultLayout(state.layouts.vertical, DEFAULT_LAYOUTS.vertical) &&
    state.hudVisible === DEFAULT_WEB_SETTINGS.hudVisible
  );
}

export function resetLayouts<T extends DriveLayoutSettings>(state: T): T {
  return {
    ...state,
    layouts: {
      horizontal: { ...DEFAULT_LAYOUTS.horizontal },
      vertical: { ...DEFAULT_LAYOUTS.vertical },
    },
    hudVisible: DEFAULT_WEB_SETTINGS.hudVisible,
  };
}

export function setAreaContent(
  layout: OrientationLayout,
  area: 'area1' | 'area2',
  content: DriveContentId,
): OrientationLayout {
  if (area === 'area1') {
    if (content === 'mapbox') return layout;
    if (layout.area1 === content) return layout;
    if (layout.area2 === content) {
      return { ...layout, area1: content, area2: layout.area1 };
    }
    return { ...layout, area1: content };
  }
  if (layout.area2 === content) return layout;
  if (layout.area1 === content) {
    if (layout.area2 === 'mapbox') return layout;
    return { ...layout, area2: content, area1: layout.area2 };
  }
  return { ...layout, area2: content };
}
