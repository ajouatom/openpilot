import { session } from '@/entities/assistant';
import { account } from './diagnosticState';
import { bluetoothStatus } from '@/entities/bluetooth';
import { mapboxConfigured } from '@/entities/destinations';
import { localizedLabel, type SystemDiagnosticRow } from '@/entities/system';
import { formatNumber, locale, t } from '@/shared/i18n';

export function remoteStatus(): string {
  const state = bluetoothStatus();
  if (!state.enabled) return t('bluetoothOff');
  if (!state.connectedCount) return t('bluetoothDisconnected');
  return t('bluetoothConnectedCount', { count: formatNumber(state.connectedCount) });
}

export function diagnosticStatus(row: SystemDiagnosticRow): string {
  if (row.id === 'chatgpt') return t(`as${session()}` as const);
  if (row.id === 'ssh-keys') {
    const count = account()?.fingerprints.length ?? 0;
    return count === 1 && row.status ? localizedLabel(row.status, locale()) : t('depthCount', { count });
  }
  if (row.id === 'mapbox-token' && !mapboxConfigured()) return t('systemMapboxMissing');
  return row.status ? localizedLabel(row.status, locale()) : '';
}
