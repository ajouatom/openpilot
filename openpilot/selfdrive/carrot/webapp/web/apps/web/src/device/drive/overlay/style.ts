import { createEffect, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities } from '@carrot/protocol';

export interface RoadStyle {
  metric: boolean;
  /** -1 nothing, 0 path, 1 adds lane lines, 2 adds road edges. */
  lanes: number;
  mode: number;
  laneMode: number;
  color: number;
  laneColor: number;
  offColor: number;
  width: number;
  /** 0 hides radar vehicles, 2 adds their position, 3 adds stopped ones. */
  radar: number;
  radarSeconds: number;
  /** The colours the driver picks by number in Settings. */
  palette: readonly string[];
  yellowLane: string;
}

const defaults: RoadStyle = {
  metric: true, lanes: 2, mode: 0, laneMode: 0, color: 13, laneColor: 13, offColor: 19, width: 100, radar: 0, radarSeconds: 0,
  palette: ['#ff5252', '#ff9900', '#ffd64a', '#53dc76', '#4e90ff', '#000080', '#8b00ff', '#bf9657', '#ffffff', '#1c1c1c'],
  yellowLane: '#ffd95e',
};

const settings = {
  ShowLaneInfo: 'lanes', ShowPathMode: 'mode', ShowPathModeLane: 'laneMode', ShowPathColor: 'color',
  ShowPathColorLane: 'laneColor', ShowPathColorCruiseOff: 'offColor', ShowPathWidth: 'width', ShowRadarInfo: 'radar',
} as const satisfies Record<string, keyof RoadStyle>;

/** The driver's own display settings, read once for each viewing. */
export function createRoadStyle(features: () => Capabilities | undefined, watching: () => boolean) {
  const [style, setStyle] = createSignal(defaults);
  createEffect(() => watching() && supportsFeature(features(), 'settings_snapshot'), wanted => {
    if (!wanted) return;
    const visit = new AbortController();
    apiJson('get', '/api/v1/settings/snapshot', { signal: visit.signal }).then(({ values, is_metric }) => {
      if (visit.signal.aborted) return;
      const next = { ...defaults, metric: is_metric !== false };
      for (const [name, key] of Object.entries(settings)) {
        const value = values[name];
        if (typeof value === 'number' && Number.isFinite(value)) next[key] = value;
      }
      const seconds = values.RadarLatFactor;
      if (typeof seconds === 'number' && Number.isFinite(seconds)) next.radarSeconds = seconds / 100;
      setStyle(next);
    }).catch(() => { /* The road is still useful in its default style. */ });
    return () => visit.abort();
  });
  return style;
}
