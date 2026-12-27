import { createSignal } from 'solid-js';
import catalog from './catalog.json';

// 04c3bc808 · model_catalog/catalog.json + jetson_spec, retired entries omitted.
export const models = catalog;
export type Model = typeof models[number];
export const current = models.find(m => m.id === 'n16')!;
export const internal = ['CD210', 'Scarab', 'K-model Nav'];
export const [nextModel, selectModel] = createSignal(current);
export const [nextInternal, selectInternal] = createSignal(internal[0]);
type Cache = 'mlReady' | 'mlVerified' | 'mlCompiled';
export const [cache, updateCache] = createSignal<Record<string, Cache | undefined>>({
  n16: 'mlCompiled', 'flip-flop': 'mlReady',
});
export const gpuStates = ['mlActive', 'mlRejected', 'mlReady', 'mlRecovery', 'mlWaiting', 'mlPower', 'mlEngaged', 'mlFallbackError'] as const;
export type GpuState = typeof gpuStates[number];
export const [gpuState, setGpuState] = createSignal<GpuState>('mlActive');
export function failureReport() {
  return { model_id: current.id, sha256: current.sha256, failure: {
    error_code: 'rejected', worker: {stage: 'verification'}, simulated: true,
  }};
}

export type Point = [number, number];
export type Areas = {left: Point[]; right: Point[]};
export const defaults: Areas = {
  left: [[20,160],[205,158],[148,290],[20,306]],
  right: [[620,160],[435,158],[492,290],[620,306]],
};
export const [areas, saveAreas] = createSignal(defaults);
export const [vision, saveVision] = createSignal({
  lane: { threshold: 60, interval: 150 },
  bsd: { threshold: 70, interval: 100, smoothing: 300 },
  enabled: true,
});
export function diagnostics() {
  const {lane, bsd, enabled} = vision();
  return {
    service: {laneModelReady:true, bsdModelReady:true},
    lane: {...lane, cameraReady:true, count:421, candidates:4, fps:1000/lane.interval, latencyMs:19, left:92, right:84},
    bsd: {...bsd, enabled, cameraReady:enabled, count:322, fps:enabled ? 1000/bsd.interval : 0, latencyMs:16, left:12, right:86},
    config:{poly_left:areas().left, poly_right:areas().right},
  };
}
