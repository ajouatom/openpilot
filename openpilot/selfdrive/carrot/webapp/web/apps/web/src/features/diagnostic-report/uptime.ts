import { useDeviceMinutes } from '@/entities/system';
import { t } from '@/shared/i18n';

export function useUptimeLabel() {
  const elapsed = useDeviceMinutes();
  return () => {
    const total = elapsed();
    return total == null ? '—' : t('depthUptime', { hours: Math.floor(total / 60), minutes: total % 60 });
  };
}
