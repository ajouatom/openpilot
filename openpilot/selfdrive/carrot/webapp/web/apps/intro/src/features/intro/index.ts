import { getLastApplied, isDemoCompleted, loadCars, restoreFile, sampleFile, setLanguage } from './api';

export const introApi = { getLastApplied, isDemoCompleted, loadCars, restoreFile, sampleFile, setLanguage };
export {
  applyIntro, car, clearPreview, enablePreview, flowSteps, hda, normalizePath, preset, preview,
  progressFor, replayIntro, resetDraft, restored, selectCar, selectHda, selectPreset, selectRestored,
  type FlowStep, type FlowStepId,
} from './state';
export { OptionCard } from './components/OptionCard';
export { ListRow } from './components/ListRow';
export { BackButton } from './components/BackButton';
export { ErrorBanner } from './components/ErrorBanner';
export { SummaryRow } from './components/SummaryRow';
export type { PresetId, RestoredBackup, AppliedSummary } from './api';
