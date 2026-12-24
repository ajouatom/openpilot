import type {
  SystemCatalog,
  SystemLabel,
  SystemLocale,
  SystemTaskId,
  SystemTaskSummary,
} from './types';

export const maintenanceIds = ['update', 'models', 'backup'] as const;
export const supportIds = ['diagnostics', 'danger'] as const;
const TASK_IDS: readonly SystemTaskId[] = [...maintenanceIds, ...supportIds];

// Route titles must be available before the device catalog arrives.
export const systemTaskNames: Record<SystemTaskId, SystemLabel> = {
  update: { ko: '업데이트', en: 'Update', 'zh-Hans': '更新' },
  models: { ko: '모델·eGPU', en: 'Models · eGPU', 'zh-Hans': '模型·eGPU' },
  backup: { ko: '백업·복원', en: 'Backup & restore', 'zh-Hans': '备份与恢复' },
  diagnostics: { ko: '진단·연결', en: 'Diagnostics & connections', 'zh-Hans': '诊断与连接' },
  danger: { ko: '전원·초기화', en: 'Power & reset', 'zh-Hans': '电源与重置' },
};

export function systemTaskHeading(catalog: SystemCatalog | null, taskId: string, locale: SystemLocale) {
  if (!isSystemTaskId(taskId)) return null;
  const label = catalog ? catalog.summaries.find(row => row.id === taskId)?.name : systemTaskNames[taskId];
  return label ? { id: taskId, name: localizedLabel(label, locale) } : null;
}

export function localizedLabel(label: SystemLabel, locale: SystemLocale): string {
  return label[locale] ?? label.ko;
}

export function isSystemTaskId(value: string): value is SystemTaskId {
  return (TASK_IDS as readonly string[]).includes(value);
}

/**
 * Localized L0 task rows. The danger task's status count is derived from the
 * catalog's danger rows instead of being stored as a literal.
 */
export function systemSummaries(catalog: SystemCatalog, locale: SystemLocale): SystemTaskSummary[] {
  return catalog.summaries.map((summary) => {
    let status = summary.status ? localizedLabel(summary.status, locale) : '';
    if (summary.id === 'danger' && summary.statusTemplate) {
      status = localizedLabel(summary.statusTemplate, locale).replace(
        '{count}',
        String(catalog.danger.groups.reduce((count, group) => count + group.rows.length, 0)),
      );
    }
    return {
      id: summary.id,
      name: localizedLabel(summary.name, locale),
      description: localizedLabel(summary.description, locale),
      status,
    };
  });
}

export function systemTaskSummary(
  catalog: SystemCatalog,
  taskId: string,
  locale: SystemLocale,
): SystemTaskSummary | null {
  if (!isSystemTaskId(taskId)) return null;
  return systemSummaries(catalog, locale).find((task) => task.id === taskId) ?? null;
}
