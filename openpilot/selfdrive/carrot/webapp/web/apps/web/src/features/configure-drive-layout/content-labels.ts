import type { DriveContentId } from '@/entities/web-settings';
import type { MessageKey } from '@/shared/i18n';

export const DRIVE_CONTENT_LABELS = {
  vision: 'driveContentVision',
  navigation: 'driveContentNavigation',
  mapbox: 'liveMapbox',
  drive_insights: 'driveContentInsights',
} as const satisfies Record<DriveContentId, MessageKey>;
