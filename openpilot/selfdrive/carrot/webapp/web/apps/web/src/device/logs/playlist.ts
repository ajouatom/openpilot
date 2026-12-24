import { createEffect, createSignal, onCleanup } from 'solid-js';
import { HttpError, type DashcamSegment } from '@carrot/protocol';
import { capture, segmentPage, wholeRoute, type Page } from './snapshot';

type Clip = { item: DashcamSegment; route: string; page: Page<DashcamSegment> };

/**
 * The clip named in the address and the rest of its trip. Independent of the paged list:
 * playback is chronological, including when the list is reversed.
 */
export function createPlaylist(video: () => string | undefined, current: (segment: string) => void) {
  const [item, setItem] = createSignal<DashcamSegment>();
  const [clips, setClips] = createSignal<DashcamSegment[]>([]);
  // Uploads must use the revision that supplied the current clip.
  const [page, setPage] = createSignal<Page<DashcamSegment>>();
  const [failed, setFailed] = createSignal(false);
  const [missing, setMissing] = createSignal(false);
  let request: AbortController | undefined;
  // Keep only the last route's metadata, never video or decoded logs.
  let cache: { route: string; revision: string; clips: DashcamSegment[] } | undefined;
  let known: Clip | undefined;
  let route = '';
  // The item signal settles later than a list that is already here.
  let shown = '';

  function show(clip: DashcamSegment) {
    shown = clip.segment;
    setItem(clip);
    current(clip.segment);
  }

  async function load(segment: string, first?: Page<DashcamSegment>) {
    request?.abort();
    const { signal } = request = new AbortController();
    const trip = route;
    setFailed(false);
    try {
      const page = first ?? await segmentPage(trip, 'asc', 0, 100, signal);
      if (signal.aborted) return;
      setPage(page);
      if (cache?.route !== trip || cache.revision !== page.revision) {
        const items = page.items.length === page.total
          ? page.items.slice().sort((a, b) => a.index - b.index)
          : await wholeRoute(trip, signal, undefined, page);
        if (signal.aborted) return;
        cache = { route: trip, revision: page.revision, clips: items.filter(clip => clip.video) };
      }
      const clip = cache.clips.find(entry => entry.segment === segment);
      if (!clip) return first ? setFailed(true) : setMissing(true);
      setClips(cache.clips);
      if (shown !== segment) show(clip);
    } catch (reason) {
      if (signal.aborted) return;
      // The trip was deleted after the address was made, or the address never named one.
      if (!first && reason instanceof HttpError && (reason.status === 404 || reason.status === 400)) setMissing(true);
      else setFailed(true);
    }
  }

  createEffect(() => {
    const id = video();
    return { id, listed: id ? clips().find(clip => clip.segment === id) : undefined };
  }, ({ id, listed }, previous) => {
    if (previous?.id === id) return;
    if (listed) return show(listed);
    request?.abort();
    shown = '';
    setItem(undefined);
    setClips([]);
    setPage(undefined);
    setFailed(false);
    setMissing(false);
    if (!id) return;
    const opened = known?.item.segment === id ? known : undefined;
    known = undefined;
    route = opened?.route ?? id.slice(0, Math.max(0, id.lastIndexOf('--')));
    if (!route) return void setMissing(true);
    // A list row already has what the player needs. An address alone is looked up first.
    if (opened) show(opened.item);
    void load(id, opened?.page);
  });

  onCleanup(() => request?.abort());
  return {
    item, clips, failed, missing,
    /** Lets the next address start without another request. */
    know: (item: DashcamSegment, route: string, page: Page<DashcamSegment>) => {
      if (item.video && page.items.some(clip => clip.segment === item.segment)) known = { item, route, page };
    },
    retry: () => {
      const id = video();
      if (id) void load(id, item() && page());
    },
    capture: () => {
      const clip = item();
      const current = page();
      return clip && current ? capture(route, current, clip) : undefined;
    },
  };
}

export type Playlist = ReturnType<typeof createPlaylist>;
