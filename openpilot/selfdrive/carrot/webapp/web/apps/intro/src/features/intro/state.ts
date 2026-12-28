import { createSignal } from 'solid-js';
import { ALL_MODELS, isHkgMaker, type CarModel } from '@/entities/car-catalog';
import { locale } from '@/shared/i18n';
import * as api from './api';
import type { PresetId, RestoredBackup } from './api';

export type FlowStepId = 'welcome' | 'restore' | 'car' | 'hda' | 'control' | 'legal' | 'review';

const PREVIEW_KEY = 'cw-intro-preview';

function readPreviewFlag(): boolean {
  if (typeof window === 'undefined') return false;
  try {
    const hash = window.location.hash || '';
    const queryStart = hash.indexOf('?');
    const query = new URLSearchParams(queryStart >= 0 ? hash.slice(queryStart + 1) : '');
    if (query.get('preview') === '1') {
      sessionStorage.setItem(PREVIEW_KEY, '1');
      return true;
    }
    return sessionStorage.getItem(PREVIEW_KEY) === '1';
  } catch {
    return false;
  }
}

const [car, setCarSignal] = createSignal<CarModel | null>(null);
const [hda, setHdaSignal] = createSignal<0 | 1 | null>(null);
const [preset, setPresetSignal] = createSignal<PresetId | null>(null);
const [restored, setRestoredSignal] = createSignal<RestoredBackup | null>(null);
const [preview, setPreviewSignal] = createSignal<boolean>(readPreviewFlag());

export { car, hda, preset, restored, preview };

// Only explicit preview URLs may supply a draft. Normal entry still requires setup.
if (typeof window !== 'undefined') {
  const query = new URLSearchParams(window.location.hash.split('?')[1]);
  if (query.get('preview') === '1') {
    const sample = query.get('sample');
    if (sample === 'backup') selectRestored(api.sampleBackup);
    if (sample === 'hkg' || sample === 'stock') {
      const model = ALL_MODELS.find((item) => item.maker === (sample === 'hkg' ? 'Hyundai' : 'Toyota'));
      if (model) {
        selectCar(model);
        if (isHkgMaker(model.maker)) selectHda(1);
        selectPreset(sample === 'hkg' ? 'radar_long' : 'stock');
      }
    }
  }
}

export function selectCar(model: CarModel): void {
  setCarSignal(model);
  setRestoredSignal(null);
  if (!isHkgMaker(model.maker)) setHdaSignal(null);
}

export function selectHda(value: 0 | 1): void {
  setHdaSignal(value);
}

export function selectPreset(value: PresetId): void {
  setPresetSignal(value);
}

export function selectRestored(result: RestoredBackup): void {
  setRestoredSignal(result);
  setCarSignal(null);
  setHdaSignal(null);
  setPresetSignal(null);
}

export function resetDraft(): void {
  setCarSignal(null);
  setHdaSignal(null);
  setPresetSignal(null);
  setRestoredSignal(null);
}

export function enablePreview(): void {
  setPreviewSignal(true);
  try {
    sessionStorage.setItem(PREVIEW_KEY, '1');
  } catch {
    // Preview still holds for this page view.
  }
}

export function clearPreview(): void {
  setPreviewSignal(false);
  try {
    sessionStorage.removeItem(PREVIEW_KEY);
  } catch {
    // Nothing to clear.
  }
}

export interface FlowStep {
  readonly id: FlowStepId;
  readonly path: string;
}

/** Steps a user actually walks through, given the current branch. */
export function flowSteps(pathname: string): readonly FlowStep[] {
  const onRestore = normalizePath(pathname) === '/intro/restore';
  if (restored() !== null || onRestore) {
    return [
      { id: 'welcome', path: '/intro' },
      { id: 'restore', path: '/intro/restore' },
      { id: 'legal', path: '/intro/legal' },
      { id: 'review', path: '/intro/review' },
    ];
  }
  const steps: FlowStep[] = [
    { id: 'welcome', path: '/intro' },
    { id: 'car', path: '/intro/car' },
  ];
  const model = car();
  if (!model || isHkgMaker(model.maker)) steps.push({ id: 'hda', path: '/intro/hda' });
  steps.push(
    { id: 'control', path: '/intro/control' },
    { id: 'legal', path: '/intro/legal' },
    { id: 'review', path: '/intro/review' },
  );
  return steps;
}

export function normalizePath(pathname: string): string {
  const trimmed = pathname.replace(/\/+$/, '');
  return trimmed === '' ? '/' : trimmed;
}

export function progressFor(pathname: string): { current: number; total: number } {
  const steps = flowSteps(pathname);
  const path = normalizePath(pathname);
  const index = steps.findIndex((step) => step.path === path);
  return {
    current: index >= 0 ? index + 1 : 1,
    total: steps.length,
  };
}

// Car, HDA and the completion marker require a fully applied preset.
export async function applyIntro(): Promise<{ applied: number; failed: number } | null> {
  const currentCar = car();
  const currentHda = hda();
  const currentPreset = preset();
  const currentRestored = restored();

  if (!currentRestored) {
    if (!currentCar) throw new Error('missing_car');
    if (!currentPreset) throw new Error('missing_preset');
    if (isHkgMaker(currentCar.maker) && currentHda === null) throw new Error('missing_hda');

    const result = await api.applyPreset(currentPreset);
    const failed = Object.keys(result.failed).length;
    if (!result.ok || failed) return { applied: Object.keys(result.applied).length, failed };
    await api.setCar(currentCar.fullName);
    if (isHkgMaker(currentCar.maker) && currentHda !== null) await api.setHda(currentHda);
    await api.complete('user_finished');
  } else {
    api.applyBackup(currentRestored);
    await api.complete('restored_file');
  }

  api.recordLastApplied({
    locale: locale(),
    carFullName: currentRestored ? null : currentCar?.fullName ?? null,
    hda: currentRestored ? null : currentHda,
    preset: currentRestored ? null : currentPreset,
    restored: currentRestored,
    completedAt: Date.now(),
  });
  return null;
}

export async function replayIntro(): Promise<void> {
  await api.resetCompletion();
  resetDraft();
  clearPreview();
}
