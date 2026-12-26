// Layout-only public API shared by the device and demo entry points.
export {
  DEFAULT_LAYOUTS,
  DRIVE_CONTENT_IDS,
  DRIVE_LAYOUT_MODES,
  RATIO_MAX,
  RATIO_MIN,
  RATIO_STEP,
  isDefaultLayout,
  isDefaultLayouts,
  isDriveContentId,
  isDriveLayoutMode,
  normalizeLayout,
  normalizeRatio,
  orientationForSize,
  resetLayouts,
  setAreaContent,
  stepRatio,
} from './model.ts';
export type {
  DriveAreaKey,
  DriveContentId,
  DriveLayoutMode,
  DriveLayoutSettings,
  DriveOrientation,
  OrientationLayout,
} from './types.ts';
