/** What the Logs address holds. The player is part of it, so reload, Back and a new tab all work. */
export type LogsLink = {
  screen: boolean;
  oldest: boolean;
  /** A dashcam segment or a screen recording, depending on `screen`. */
  video?: string;
  analysis?: boolean;
  /** Where playback starts, in seconds. */
  at?: number;
};

export function readLink(href: string): LogsLink {
  const params = new URLSearchParams(href.split('?')[1]);
  const at = params.get('at');
  return {
    screen: params.get('filter') === 'screen',
    oldest: params.get('sort') === 'oldest',
    video: params.get('video') ?? undefined,
    analysis: params.get('analysis') === '1',
    at: at === null ? undefined : Number(at),
  };
}

export function logsHref({ screen, oldest, video, analysis, at }: LogsLink) {
  const params = new URLSearchParams();
  if (screen) params.set('filter', 'screen');
  if (oldest) params.set('sort', 'oldest');
  if (video) {
    params.set('video', video);
    if (analysis) params.set('analysis', '1');
    if (at !== undefined) params.set('at', String(at));
  }
  const query = params.toString();
  return query ? '/logs?' + query : '/logs';
}
