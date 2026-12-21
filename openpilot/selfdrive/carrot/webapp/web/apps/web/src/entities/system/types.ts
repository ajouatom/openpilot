export type SystemLocale = 'ko' | 'en' | 'zh-Hans';

export type SystemLabel = Record<SystemLocale, string>;

export type SystemTaskId = 'update' | 'models' | 'backup' | 'diagnostics' | 'danger';

export type SystemStatus = 'idle' | 'loading' | 'ready' | 'error';

export type SystemActionTone = 'primary' | 'secondary' | 'danger';

export type SystemActionSize = 'sm' | 'md';

export interface SystemConfirmCopy {
  title: SystemLabel;
  body: SystemLabel;
}

export interface SystemAction {
  id: string;
  label: SystemLabel;
  message: SystemLabel;
  disabled?: boolean;
  tone?: SystemActionTone;
  size?: SystemActionSize;
  confirm?: SystemConfirmCopy;
}

export interface SystemSummarySource {
  id: SystemTaskId;
  name: SystemLabel;
  description: SystemLabel;
  status?: SystemLabel;
  /** Localized count template ({count}); used when the status is derived from catalog rows. */
  statusTemplate?: SystemLabel;
}

export interface SystemTaskSummary {
  id: SystemTaskId;
  name: string;
  description: string;
  status: string;
}

export interface SystemModelRow {
  id: string;
  name: string;
  description: SystemLabel;
  status: SystemLabel;
}

export interface SystemActionRow {
  id: string;
  title: SystemLabel;
  description: SystemLabel;
  action: SystemAction;
}

export interface SystemDiagnosticRow {
  connection?: boolean;
  result?: SystemLabel;
  id: string;
  title: SystemLabel;
  description: SystemLabel;
  status?: SystemLabel;
  message: SystemLabel;
}

export interface SystemDangerRow {
  verb: SystemLabel;
  id: string;
  title: SystemLabel;
  description: SystemLabel;
  message: SystemLabel;
}

export interface SystemDeviceStatusRow {
  id: string;
  label: SystemLabel;
  value: SystemLabel;
}

export interface SystemDeviceInfoField {
  id: string;
  label: SystemLabel;
  value: SystemLabel;
  mono?: boolean;
  available?: boolean;
}

export interface SystemDeviceInfoGroup {
  id: string;
  title: SystemLabel;
  rows: readonly SystemDeviceInfoField[];
}

export interface SystemRecentItem {
  id: string;
  title: SystemLabel;
  time: SystemLabel;
}

export interface SystemActivityEntry {
  id: string;
  taskId?: SystemTaskId;
  status?: 'running' | 'failed' | 'done';
  action?: string;
  log?: string;
  progress?: number;
  error?: string;
  message: SystemLabel;
  createdAt: number;
}

type UpdateAction = SystemAction & { command?: string };

export interface SystemUpdateDetail {
  actions: readonly UpdateAction[];
  quick: readonly UpdateAction[];
  advanced: readonly UpdateAction[];
}

export interface SystemModelsDetail {
  meta: SystemLabel;
  rows: readonly SystemModelRow[];
  actions: readonly SystemAction[];
}

export interface SystemBackupDetail {
  meta: SystemLabel;
  rows: readonly SystemActionRow[];
}

export interface SystemDiagnosticsDetail {
  rows: readonly SystemDiagnosticRow[];
}

export interface SystemTerminalDetail {
  meta: SystemLabel;
  label: SystemLabel;
  path: string;
  prompt: string;
  content: string;
  actions: readonly SystemAction[];
}

export interface SystemDangerDetail {
  groups: readonly {
    id: string;
    title: SystemLabel;
    rows: readonly SystemDangerRow[];
  }[];
}

export interface SystemCatalog {
  runtime: { boot_time: string };
  accelerator: { kind: 'jetson' | 'egpu'; connected: boolean };
  updateAvailable: boolean;
  summaries: readonly SystemSummarySource[];
  deviceStatus: readonly SystemDeviceStatusRow[];
  deviceInfo: readonly SystemDeviceInfoGroup[];
  recent: readonly SystemRecentItem[];
  update: SystemUpdateDetail;
  models: SystemModelsDetail;
  backup: SystemBackupDetail;
  diagnostics: SystemDiagnosticsDetail;
  terminal: SystemTerminalDetail;
  danger: SystemDangerDetail;
}
