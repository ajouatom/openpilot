import { installedBranch, installedCommit } from '@/entities/maintenance';
import { localizedLabel, type SystemDeviceInfoField, type SystemLocale } from '@/entities/system';

/** The catalog is a snapshot. A simulated install or checkout can change the running revision. */
export function deviceInfoValue(row: SystemDeviceInfoField, language: SystemLocale) {
  if (row.id === 'branch') return installedBranch();
  if (row.id === 'commit') return installedCommit();
  return localizedLabel(row.value, language);
}
