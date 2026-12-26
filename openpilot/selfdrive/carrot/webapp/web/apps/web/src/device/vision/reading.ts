import type { VisionStatus } from '@carrot/protocol';

export const sides = ['left', 'right'] as const;
export const kinds = ['lane', 'bsd'] as const;
export type Side = typeof sides[number];
export type Kind = typeof kinds[number];
type Reading = { label: 'unset' | 'unknown' | 'detected' | 'clear' | 'solid' | 'dashed'; confidence?: number };

/** Why this detector has no result right now. */
export function reason(data: VisionStatus, kind: Kind): 'paused' | 'failed' | 'preparing' | 'idle' | undefined {
  const bsd = kind === 'bsd';
  if (bsd ? !data.bsdEnabled : !data.lane.enabled) return 'paused';
  const model = bsd ? data.model : data.lane;
  if (!model.loaded) return model.error ? 'failed' : 'preparing';
  if (bsd && data.camera.available && !data.gate.active) return 'idle';
}

/** A side without a current result stays unknown. Never read it as clear. */
export function reading(data: VisionStatus, kind: Kind, side: Side): Reading {
  if (kind === 'bsd' && !data.configuredSides.includes(side)) return { label: 'unset' };
  if (reason(data, kind)) return { label: 'unknown' };
  if (kind === 'bsd') {
    const value = data.vehicleSide[side];
    if (!data.camera.available || !value.valid) return { label: 'unknown' };
    return { label: value.active ? 'detected' : 'clear', confidence: value.confidence };
  }
  const { result, resultFresh, cameraAvailable } = data.lane;
  const line = side === 'left' ? result.leftLine : result.rightLine;
  if (!cameraAvailable || !resultFresh || !result.valid || (line !== 1 && line !== 0)) return { label: 'unknown' };
  return { label: line === 1 ? 'solid' : 'dashed', confidence: side === 'left' ? result.leftConf : result.rightConf };
}
