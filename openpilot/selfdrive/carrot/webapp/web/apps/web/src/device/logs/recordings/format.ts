import type { ScreenRecording } from '@carrot/protocol';
import { formatScreenDuration } from '@/entities/logs/presentation';
import { recordingUrl } from './catalog';

// The recorder writes its own wall clock. Do not shift it to the browser's zone.
export function recordedTime(name: string) {
  const match = /^(\d{4})(\d{2})(\d{2})-(\d{2})(\d{2})(\d{2})\.mp4$/i.exec(name);
  if (!match) return;
  const [, year, month, day, hour, minute, second] = match;
  const stamp = `${year}-${month}-${day}T${hour}:${minute}:${second}`;
  const date = new Date(stamp + 'Z');
  if (Number.isFinite(date.valueOf()) && date.toISOString().startsWith(stamp)) return stamp.replace('T', ' ');
}

export function duration(item: ScreenRecording) {
  if (item.duration_ms != null) return formatScreenDuration(item.duration_ms / 1000);
}

export function downloadFile(item: ScreenRecording, title: string) {
  return { url: recordingUrl(item.id, 'download'), title, label: title + ' · ' + item.name };
}
