import { createMemo, createSignal } from 'solid-js';
import type { PreferencesSource } from '@carrot/device-entry';
import type { WebPreferences, WebPreferencesPatch } from '@carrot/protocol';
import {
  DEFAULT_LAYOUTS, isDriveContentId, isDriveLayoutMode, normalizeRatio,
  type DriveLayoutSettings, type DriveOrientation, type OrientationLayout,
} from '@/entities/web-settings/layout';

function readLayout(data: WebPreferences, direction: DriveOrientation): OrientationLayout | undefined {
  const mode = data[`carrot_navi_${direction}_mode`];
  const area1 = data[`carrot_navi_${direction}_area_1`];
  const area2 = data[`carrot_navi_${direction}_area_2`];
  const ratio = direction === 'horizontal' ? data.carrot_navi_split_ratio : data.carrot_navi_vertical_split_ratio;
  if (!isDriveLayoutMode(mode) || !isDriveContentId(area1) || area1 === 'mapbox'
    || !isDriveContentId(area2) || area1 === area2 || typeof ratio !== 'string'
    || normalizeRatio(ratio, DEFAULT_LAYOUTS[direction].ratio).toFixed(2) !== ratio) return;
  return { mode, area1, area2, ratio: Number(ratio) };
}

export function layoutChanges(before: DriveLayoutSettings, after: DriveLayoutSettings) {
  const patch: WebPreferencesPatch = {};
  for (const direction of ['horizontal', 'vertical'] as const) {
    const old = before.layouts[direction];
    const next = after.layouts[direction];
    if (old.mode !== next.mode) patch[`carrot_navi_${direction}_mode`] = next.mode;
    if (old.area1 !== next.area1) patch[`carrot_navi_${direction}_area_1`] = next.area1;
    if (old.area2 !== next.area2) patch[`carrot_navi_${direction}_area_2`] = next.area2;
    if (old.ratio !== next.ratio) {
      const field = direction === 'horizontal' ? 'carrot_navi_split_ratio' : 'carrot_navi_vertical_split_ratio';
      patch[field] = next.ratio.toFixed(2);
    }
  }
  if (before.hudVisible !== after.hudVisible) patch.drive_hud_visible = after.hudVisible;
  return patch;
}

export function createLayout(source: PreferencesSource) {
  // The standalone server has no settings directory. Temporary display
  // changes in that tab must never be replayed against a later connection.
  const [local, setLocal] = createSignal<DriveLayoutSettings>({ layouts: DEFAULT_LAYOUTS, hudVisible: true });
  const [pending, setPending] = createSignal<DriveLayoutSettings>();
  const stored = createMemo(() => {
    const data = source.data();
    if (!data || typeof data.drive_hud_visible !== 'boolean') return;
    const horizontal = readLayout(data, 'horizontal');
    const vertical = readLayout(data, 'vertical');
    if (horizontal && vertical) return { layouts: { horizontal, vertical }, hudVisible: data.drive_hud_visible };
  });
  const settings = () => pending() ?? stored() ?? local();
  const disabled = () => !!pending() || (source.supported() && (!source.writable() || !stored()
    || source.status() === 'loading' || source.status() === 'saving'));

  async function change(next: DriveLayoutSettings) {
    if (disabled()) return;
    if (!source.supported()) return setLocal(next);
    const body = layoutChanges(settings(), next);
    if (!Object.keys(body).length) return;
    setPending(next);
    try { await source.saveFields(body); }
    finally { setPending(undefined); }
  }

  function resize(direction: DriveOrientation, ratio: number) {
    const current = settings();
    const pane = { ...current.layouts[direction], ratio };
    void change({ ...current, layouts: { ...current.layouts, [direction]: pane } });
  }
  return { settings, stored, disabled, change, resize };
}
