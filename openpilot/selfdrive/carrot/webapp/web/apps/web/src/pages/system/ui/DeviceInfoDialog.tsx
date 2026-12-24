import { createMemo } from 'solid-js';
import { DeviceInfoDialog as SharedDeviceInfoDialog } from '@/shared/ui/device-info';
import { localizedLabel, type SystemDeviceInfoGroup } from '@/entities/system';
import { deviceInfoValue } from '@/features/device-settings';
import { locale, t } from '@/shared/i18n';

export interface DeviceInfoDialogProps {
  open: boolean;
  groups: readonly SystemDeviceInfoGroup[];
  onClose: () => void;
  onCopyStart: () => void;
  onCopied: (message: string) => void;
}

export function DeviceInfoDialog(props: DeviceInfoDialogProps) {
  const groups = createMemo(() => props.groups.map(group => ({
    id: group.id,
    title: localizedLabel(group.title, locale()),
    rows: group.rows.map(row => ({
      id: row.id,
      label: localizedLabel(row.label, locale()),
      value: deviceInfoValue(row, locale()),
      available: row.available,
      mono: row.mono,
      sensitive: ['imei', 'dongle', 'serial', 'ip'].includes(row.id),
    })),
  })));
  return (
    <SharedDeviceInfoDialog open={props.open} groups={groups()} onClose={props.onClose}
      onCopyStart={props.onCopyStart} onCopied={props.onCopied} labels={{
        title: t('systemDeviceInfoTitle'), close: t('close'), copyAll: t('systemDeviceInfoCopyAll'),
        copied: t('systemDeviceInfoCopied'), manual: t('systemDeviceInfoManual'),
        copyRow: (label, value) => t('systemDeviceInfoCopyRow', { label, value }),
        rowCopied: label => t('systemDeviceInfoRowCopied', { label }),
      }} />
  );
}
