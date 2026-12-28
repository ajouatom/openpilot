import { createEffect } from 'solid-js';
import type { DashcamRoute, DashcamSegment } from '@carrot/protocol';
import { createPages } from './pages';
import { capture, segmentId, segmentPage, type Order, type SegmentSelection } from './snapshot';

// In all mode the map contains exclusions, including after a page or sort change.
export type Selection = { revision: string; all: boolean; ids: Map<string, DashcamSegment> };

/** One card's segments. Checks live in the catalog, so they outlast an off-screen or refreshed card. */
export function createSegments(route: DashcamRoute, order: () => Order,
  saved: () => Selection | undefined, save: (value: Selection | undefined) => void) {
  const pages = createPages(20, segmentId, () => save(undefined));
  let started = false;

  function load(restart = false) {
    started = true;
    return pages.load((offset, limit, signal) => segmentPage(route.route, order(), offset, limit, signal), restart);
  }

  createEffect(order, (_, previous) => {
    if (previous !== undefined && started) void load(true);
  });

  async function ready() {
    if (!pages.page()) await load();
    return pages.page();
  }

  function selection() {
    const value = saved();
    return value && value.revision === pages.page()?.revision ? value : undefined;
  }

  function selectedCount() {
    const value = selection();
    return value?.all ? pages.total() - value.ids.size : value?.ids.size ?? 0;
  }

  function allSelected(): boolean | 'mixed' {
    const count = selectedCount();
    return count === 0 ? false : count === pages.total() ? true : 'mixed';
  }

  function selected(item: DashcamSegment) {
    const value = selection();
    return !!value && value.all !== value.ids.has(item.segment);
  }

  function toggle(item: DashcamSegment) {
    const page = pages.page();
    if (!page || !pages.has(item.segment)) return;
    const current = selection();
    const ids = new Map(current?.ids);
    if (!ids.delete(item.segment)) ids.set(item.segment, item);
    save({ revision: page.revision, all: current?.all ?? false, ids });
  }

  function toggleAll() {
    const page = pages.page();
    if (page?.total) save(allSelected() === true ? undefined : { revision: page.revision, all: true, ids: new Map() });
  }

  function captureSelected(): SegmentSelection | undefined {
    const value = selection();
    const count = selectedCount();
    if (!value || !count) return;
    return {
      route: route.route, revision: value.revision, count, all: value.all,
      ids: Array.from(value.ids.keys(), name => name.slice(route.route.length + 2)),
    };
  }

  function captureItem(item: DashcamSegment) {
    const page = pages.page();
    return page && pages.has(item.segment) ? capture(route.route, page, item) : undefined;
  }

  return {
    page: pages.page, items: pages.items, total: pages.total, loading: pages.loading, failed: pages.failed,
    more: pages.more, start: () => { if (!started) void load(); }, load: () => { void load(); }, ready,
    selected, selectedCount, allSelected, toggle, toggleAll, clear: () => save(undefined),
    captureSelected, captureItem,
    captureAll: async () => {
      const page = await ready();
      return page?.total ? capture(route.route, page) : undefined;
    },
  };
}

export type Segments = ReturnType<typeof createSegments>;
