import type { DriveContentId } from '@/entities/web-settings/layout';
import type { DriveLayoutCopy } from '@/shared/lib/drive-copy';

export const DRIVE_CONTENT_LABELS = {
  vision: 'driveContentVision',
  navigation: 'driveContentNavigation',
  mapbox: 'liveMapbox',
  drive_insights: 'driveContentInsights',
} as const satisfies Record<DriveContentId, keyof DriveLayoutCopy>;
