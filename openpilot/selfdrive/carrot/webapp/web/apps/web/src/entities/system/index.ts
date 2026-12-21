// Public API of the system entity (explicit named exports only).
export {
  isSystemTaskId,
  maintenanceIds,
  supportIds,
  localizedLabel,
  systemSummaries,
  systemTaskHeading,
  systemTaskSummary,
} from './model';
export { systemPreference, systemPreferences } from './preferences';
export { systemGateway } from './api';
export type { SystemGateway } from './api';
export {
  loadSystem,
  recordSystemActivity,
  reloadSystem,
  restartMockDevice,
  useDeviceMinutes,
  systemActivity,
  systemCatalog,
  systemStatus,
} from './store';
export type {
  SystemAction,
  SystemActionRow,
  SystemActionSize,
  SystemActionTone,
  SystemActivityEntry,
  SystemBackupDetail,
  SystemCatalog,
  SystemConfirmCopy,
  SystemDangerDetail,
  SystemDangerRow,
  SystemDeviceInfoField,
  SystemDeviceInfoGroup,
  SystemDeviceStatusRow,
  SystemDiagnosticRow,
  SystemDiagnosticsDetail,
  SystemLabel,
  SystemLocale,
  SystemModelRow,
  SystemModelsDetail,
  SystemRecentItem,
  SystemStatus,
  SystemSummarySource,
  SystemTaskId,
  SystemTaskSummary,
  SystemTerminalDetail,
  SystemUpdateDetail,
} from './types';
