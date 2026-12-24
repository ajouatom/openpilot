// The cluster HUD without its demo adapter. The widgets are plain JS shared with the device screen.
// @ts-expect-error No declarations.
import { createHudOverlay as create } from './legacy/hud/index.js';
// @ts-expect-error No declarations.
import { deriveVehicleHudPayload as derive } from './legacy/hud/data_bridge.js';
// @ts-expect-error No declarations.
import { COLORS } from './legacy/hud/tokens.js';

export interface HudOverlay {
  root: HTMLElement;
  activate(): void;
  deactivate(): void;
  update(payload: object): void;
  startLayout(target: Window): void;
  destroy(): void;
}

export const createHudOverlay: (doc: Document, fontUrl?: string) => HudOverlay = create;
/** The rules for cruise overrides, lane mode and traffic lights, from cereal-shaped readings. */
export const deriveVehicleHudPayload: (state: object) => object = derive;
export type HudColors = Record<'white' | 'carrot' | 'blue' | 'amber' | 'override' | 'limit', string>;
export const hudColors: HudColors = COLORS;
