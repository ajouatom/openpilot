export type DriveOrientation = 'horizontal' | 'vertical';
export type DriveAreaKey = 'area1' | 'area2';
export type DriveLayoutMode = 'split' | 'area_1' | 'area_2';
export type DriveContentId = 'vision' | 'navigation' | 'mapbox' | 'drive_insights';
export type DisplayMode = 'fit' | 'normal' | 'crop';
export type ReplayTab = 'events' | 'graphs' | 'sensors' | 'advanced';

export interface OrientationLayout {
  mode: DriveLayoutMode;
  area1: DriveContentId;
  area2: DriveContentId;
  /** Share of area 1 while split, 0.30–0.70 in 0.05 steps. */
  ratio: number;
}

export interface DriveLayoutSettings {
  layouts: Record<DriveOrientation, OrientationLayout>;
  hudVisible: boolean;
}

export interface WebSettingsState extends DriveLayoutSettings {
  displayMode: DisplayMode;
  soundEnabled: boolean;
  replayHudVisible: boolean;
  replayTab: ReplayTab;
}
