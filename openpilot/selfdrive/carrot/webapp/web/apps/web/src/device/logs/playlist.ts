import { createSignal, onCleanup } from 'solid-js';
import type { DashcamSegment } from '@carrot/protocol';
import { wholeRoute, type Page, type SegmentSelection } from './snapshot';

// Independent of the paged list: playback is chronological, including when the list is reversed.
export function createPlaylist(leave: (segment: string) => void) {
  const [item, setItem] = createSignal<DashcamSegment>();
  const [clips, setClips] = createSignal<DashcamSegment[]>([]);
  const [failed, setFailed] = createSignal(false);
  let request: AbortController | undefined;
  // Keep only the last route's metadata, never video or decoded logs.
  let cache: { route: string; revision: string; clips: DashcamSegment[] } | undefined;
  let snapshot: { route: string; page: Page<DashcamSegment>; first: string } | undefined;

  async function load() {
    if (!snapshot) return;
    const { route, page, first } = snapshot;
    request?.abort();
    const { signal } = request = new AbortController();
    setFailed(false);
    try {
      if (cache?.route !== route || cache.revision !== page.revision) {
        const items = page.items.length === page.total
          ? page.items.slice().sort((a, b) => a.index - b.index)
          : await wholeRoute(route, signal, undefined, page);
        if (signal.aborted) return;
        cache = { route, revision: page.revision, clips: items.filter(clip => clip.video) };
      }
      if (cache.clips.some(clip => clip.segment === first)) setClips(cache.clips);
      else setFailed(true);
    } catch {
      if (!signal.aborted) setFailed(true);
    }
  }

  function open(first: DashcamSegment, route: string, page: Page<DashcamSegment>) {
    if (item() || !first.video || !page.items.includes(first)) return;
    snapshot = { route, page, first: first.segment };
    setItem(first);
    void load();
  }

  function select(segment: string) {
    const current = item();
    if (!current || current.segment === segment) return;
    const target = clips().find(clip => clip.segment === segment);
    if (!target) return;
    leave(current.segment);
    setItem(target);
  }

  // Downloads and uploads must use the revision that supplied the current clip.
  function capture(clip: DashcamSegment): SegmentSelection | undefined {
    if (!snapshot || item() !== clip) return;
    const { route, page } = snapshot;
    return { route, revision: page.revision, count: 1, all: false, ids: [clip.segment.slice(route.length + 2)] };
  }

  function close() {
    const last = item();
    if (!last || !snapshot) return;
    request?.abort();
    snapshot = undefined;
    setItem(undefined);
    setClips([]);
    setFailed(false);
    leave(last.segment);
  }

  onCleanup(close);
  return { item, clips, failed, retry: load, select, open, close, capture };
}

export type Playlist = ReturnType<typeof createPlaylist>;
