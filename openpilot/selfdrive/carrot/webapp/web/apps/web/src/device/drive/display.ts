import type { WebPreferences } from '@carrot/protocol';

export type DisplayMode = 'normal' | 'crop';

/** The old web also had a smaller size, "fit". Both show the whole picture without a margin now. */
export const displayMode = (saved?: WebPreferences['vision_display_mode']): DisplayMode => saved === 'crop' ? 'crop' : 'normal';
