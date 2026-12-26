import { ALL_MODELS, CAR_CATALOG, type CarCatalog } from '@/entities/car-catalog';
import backupKeys from './backup-keys.json';
import type { Locale } from '@/shared/i18n';

export type PresetId = 'radar_long' | 'camera_long' | 'stock';

export interface RestoredBackup {
  readonly fileName: string;
  readonly count: number;
}

export interface AppliedSummary {
  readonly locale: Locale;
  readonly carFullName: string | null;
  readonly hda: 0 | 1 | null;
  readonly preset: PresetId | null;
  readonly restored: RestoredBackup | null;
  readonly completedAt: number;
}

/** Test/demo switches, set through window.__CW_INTRO_MOCK__ before the app boots. */
export interface IntroMockOptions {
  delayMs?: number;
  failApply?: boolean;
  failedPresetKeys?: readonly string[];
  failRestore?: boolean;
  emptyCars?: boolean;
}

declare global {
  interface Window {
    __CW_INTRO_MOCK__?: IntroMockOptions;
    __CW_INTRO_DEVICE__?: Record<string, unknown>;
  }
}

const COMPLETED_KEY = 'cw-intro-demo-v1';
const LAST_APPLIED_KEY = 'cw-intro-demo-last';

const deviceParams: Record<string, unknown> = {};
if (typeof window !== 'undefined') window.__CW_INTRO_DEVICE__ = deviceParams;

function options(): IntroMockOptions {
  return (typeof window !== 'undefined' && window.__CW_INTRO_MOCK__) || {};
}

function wait(defaultMs: number): Promise<void> {
  const settings = options();
  const ms = typeof settings.delayMs === 'number' ? settings.delayMs : defaultMs;
  if (ms <= 0) return Promise.resolve();
  return new Promise((resolve) => window.setTimeout(resolve, ms));
}

interface CompletedState {
  completed: boolean;
  reason: string;
  completedAt: number;
}

function readCompleted(): CompletedState | null {
  try {
    const raw = localStorage.getItem(COMPLETED_KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw) as Partial<CompletedState>;
    if (parsed && parsed.completed === true) {
      return {
        completed: true,
        reason: typeof parsed.reason === 'string' ? parsed.reason : 'user_finished',
        completedAt: typeof parsed.completedAt === 'number' ? parsed.completedAt : 0,
      };
    }
  } catch {
    // Unreadable demo state is treated as not completed.
  }
  return null;
}

function writeCompleted(reason: string): CompletedState {
  const state: CompletedState = { completed: true, reason, completedAt: Date.now() };
  try {
    localStorage.setItem(COMPLETED_KEY, JSON.stringify(state));
  } catch {
    // Completion still holds for this session in the caller.
  }
  return state;
}

export function isDemoCompleted(): boolean {
  return Boolean(readCompleted());
}

export async function getIntroState(): Promise<{ shouldShow: boolean; reason: string }> {
  await wait(120);
  const state = readCompleted();
  return state ? { shouldShow: false, reason: state.reason } : { shouldShow: true, reason: 'fresh_install' };
}

export async function resetCompletion(): Promise<void> {
  try {
    localStorage.removeItem(COMPLETED_KEY);
    sessionStorage.removeItem(LAST_APPLIED_KEY);
  } catch {
    // Nothing to clear.
  }
}

export async function setLanguage(_locale: Locale): Promise<{ ok: true }> {
  await wait(120);
  return { ok: true };
}

export async function loadCars(): Promise<CarCatalog> {
  await wait(180);
  if (options().emptyCars) throw new Error('cars_unavailable');
  return CAR_CATALOG;
}

export async function setCar(fullName: string): Promise<{ ok: true }> {
  await wait(140);
  const known = ALL_MODELS.some((model) => model.fullName === fullName);
  if (!known) throw new Error('unknown_car');
  deviceParams.CarSelected3 = fullName;
  return { ok: true };
}

export async function setHda(value: 0 | 1): Promise<{ ok: true }> {
  await wait(140);
  if (value !== 0 && value !== 1) throw new Error('invalid_hda');
  deviceParams.CanfdHDA2 = value;
  return { ok: true };
}

export interface PresetResult {
  readonly ok: boolean;
  readonly preset: PresetId;
  readonly applied: Readonly<Record<string, number>>;
  readonly failed: Readonly<Record<string, string>>;
}

/** Reproduce the per-key result from /api/intro/apply_preset, including partial writes. */
export async function applyPreset(preset: PresetId): Promise<PresetResult> {
  await wait(420);
  if (options().failApply) throw new Error('apply_failed');
  const values = {
    HyundaiCameraSCC: preset === 'stock' ? 0 : 1,
    SpeedFromPCM: preset === 'stock' ? 2 : 0,
    EnableCornerRadar: preset === 'radar_long' ? 1 : 0,
    AutoCruiseControl: preset === 'stock' ? 0 : 1,
    AutoEngage: 2,
    DriverMonitoringMode: 0,
    EnableRadarTracks: 0,
  };
  const applied: Record<string, number> = {};
  const failed: Record<string, string> = {};
  const rejected = new Set(options().failedPresetKeys);
  for (const [key, value] of Object.entries(values)) {
    if (rejected.has(key)) {
      failed[key] = 'mock_write_failed';
    } else {
      deviceParams[key] = value;
      applied[key] = value;
    }
  }
  const ok = !Object.keys(failed).length;
  if (ok) deviceParams.IntroPreset = preset;
  return { ok, preset, applied, failed };
}

export async function complete(reason: string): Promise<{ ok: true; state: CompletedState }> {
  await wait(140);
  const state = writeCompleted(reason);
  return { ok: true, state };
}

// carrot_settings.json names + intro vehicle fields, excluding services/params.py session-only and excluded keys.
const supportedKeys = new Set(backupKeys);
const sampleValues = {
  CarSelected3: 'Hyundai Sonata 2020-23',
  CanfdHDA2: 1,
  HyundaiCameraSCC: 1,
  SpeedFromPCM: 0,
};

export const sampleBackup: RestoredBackup = {
  fileName: 'params_backup_demo.json',
  count: Object.keys(sampleValues).length,
};

export function sampleFile(): File {
  return new File([JSON.stringify(sampleValues)], sampleBackup.fileName, { type: 'application/json' });
}

export function applyBackup(backup: RestoredBackup): void {
  deviceParams.RestoredFrom = backup.fileName;
}

export async function restoreFile(file: File): Promise<RestoredBackup> {
  await wait(280);
  if (options().failRestore) throw new Error('restore_failed');
  let text: string;
  try {
    text = await file.text();
  } catch {
    throw new Error('unreadable');
  }
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch {
    throw new Error('invalid_json');
  }
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) throw new Error('invalid_backup');
  const count = Object.entries(parsed).filter(([key, value]) =>
    supportedKeys.has(key) && ['number', 'string', 'boolean'].includes(typeof value),
  ).length;
  if (count === 0) throw new Error('empty_backup');
  return { fileName: file.name, count };
}

export function recordLastApplied(summary: AppliedSummary): void {
  try {
    sessionStorage.setItem(LAST_APPLIED_KEY, JSON.stringify(summary));
  } catch {
    // The landing placeholder can live without the summary.
  }
}

export function getLastApplied(): AppliedSummary | null {
  try {
    const raw = sessionStorage.getItem(LAST_APPLIED_KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw) as Partial<AppliedSummary>;
    if (!parsed || typeof parsed !== 'object') return null;
    return {
      locale: parsed.locale === 'ko' || parsed.locale === 'en' || parsed.locale === 'zh-Hans' ? parsed.locale : 'ko',
      carFullName: typeof parsed.carFullName === 'string' ? parsed.carFullName : null,
      hda: parsed.hda === 0 || parsed.hda === 1 ? parsed.hda : null,
      preset: parsed.preset === 'radar_long' || parsed.preset === 'camera_long' || parsed.preset === 'stock' ? parsed.preset : null,
      restored: parsed.restored && typeof parsed.restored.fileName === 'string' && typeof parsed.restored.count === 'number'
        ? { fileName: parsed.restored.fileName, count: parsed.restored.count }
        : null,
      completedAt: typeof parsed.completedAt === 'number' ? parsed.completedAt : 0,
    };
  } catch {
    return null;
  }
}
