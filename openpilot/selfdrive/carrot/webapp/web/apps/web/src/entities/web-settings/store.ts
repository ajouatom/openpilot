import { createSignal } from 'solid-js';
import { loadStoredWebSettings, saveStoredWebSettings } from './api';
import {
  DEFAULT_LAYOUTS,
  DEFAULT_WEB_SETTINGS,
  isDisplayMode,
  isDriveContentId,
  isDriveLayoutMode,
  normalizeRatio,
  normalizeWebSettings,
  nextDisplayMode,
  resetLayouts,
  setAreaContent as applyAreaContent,
} from './model';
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

const [webSettings, setWebSettings] = createSignal<WebSettingsState>(
  normalizeWebSettings(loadStoredWebSettings()),
);

export { webSettings };

function commit(next: WebSettingsState): void {
  setWebSettings(next);
  saveStoredWebSettings(next);
}

export function setDriveLayoutSettings({ layouts, hudVisible }: DriveLayoutSettings): void {
  commit({ ...webSettings(), layouts, hudVisible });
}

function updateLayout(
  orientation: DriveOrientation,
  updater: (layout: OrientationLayout) => OrientationLayout,
): void {
  const current = webSettings();
  const updated = updater(current.layouts[orientation]);
  if (updated === current.layouts[orientation]) return;
  commit({
    ...current,
    layouts: { ...current.layouts, [orientation]: updated },
  });
}

export function setLayoutMode(orientation: DriveOrientation, mode: DriveLayoutMode): void {
  if (!isDriveLayoutMode(mode)) return;
  updateLayout(orientation, (layout) => (layout.mode === mode ? layout : { ...layout, mode }));
}

export function setAreaContent(
  orientation: DriveOrientation,
  area: 'area1' | 'area2',
  content: DriveContentId,
): void {
  if (!isDriveContentId(content)) return;
  updateLayout(orientation, (layout) => applyAreaContent(layout, area, content));
}

export function swapLayoutAreas(orientation: DriveOrientation): void {
  updateLayout(orientation, (layout) =>
    layout.area1 === layout.area2 || layout.area2 === 'mapbox'
      ? layout
      : { ...layout, area1: layout.area2, area2: layout.area1 },
  );
}

export function setLayoutRatio(orientation: DriveOrientation, ratio: number): void {
  updateLayout(orientation, (layout) => {
    const normalized = normalizeRatio(ratio, layout.ratio);
    return normalized === layout.ratio ? layout : { ...layout, ratio: normalized };
  });
}

export function resetLayoutDefaults(): void {
  commit(resetLayouts(webSettings()));
}

export function setDisplayMode(mode: DisplayMode): void {
  if (!isDisplayMode(mode)) return;
  const current = webSettings();
  if (current.displayMode === mode) return;
  commit({ ...current, displayMode: mode });
}

export function cycleDisplayMode(): void {
  setDisplayMode(nextDisplayMode(webSettings().displayMode));
}

export function setHudVisible(visible: boolean): void {
  const current = webSettings();
  if (current.hudVisible === visible) return;
  commit({ ...current, hudVisible: visible });
}

export function setSoundEnabled(enabled: boolean): void {
  const current = webSettings();
  if (current.soundEnabled === enabled) return;
  commit({ ...current, soundEnabled: enabled });
}

export function toggleSound(): void {
  setSoundEnabled(!webSettings().soundEnabled);
}

export function setReplayHudVisible(visible: boolean): void {
  const current = webSettings();
  if (current.replayHudVisible === visible) return;
  commit({ ...current, replayHudVisible: visible });
}

export function setReplayTab(tab: ReplayTab): void {
  const current = webSettings();
  if (current.replayTab === tab) return;
  commit({ ...current, replayTab: tab });
}

export { DEFAULT_LAYOUTS, DEFAULT_WEB_SETTINGS };
