import { onSettled, Show } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { DetailHeader } from '@/shared/ui/detail-header';
import { systemPreference } from '@/entities/system';
import { DeviceSettings } from '@/features/device-settings';
import { NavigationRows } from '@/features/web-preferences';
import { t } from '@/shared/i18n';
import '@/shared/ui/system-card';
import './system.css';

// Preserve saved bookmarks without keeping a second set of preference controls.
export function LegacyPreferencesLink() {
  const location = useLocation();
  const navigate = useNavigate();
  onSettled(() => {
    const tab = location.pathname === '/system/web' ? location.query.tab : undefined;
    const target = tab === 'upload' ? '/system/diagnostics?focus=upload'
      : tab === 'navigation' ? '/system/navigation'
      : '/system';
    navigate(target, { replace: true, scroll: false });
  });
  return null;
}

export function SystemPreferencesPage() {
  const location = useLocation();
  const navigate = useNavigate();
  const item = () => systemPreference(location.pathname);
  onSettled(() => {
    // Redirect bookmarks created while the two browser groups were under Device.
    const group = location.query.group;
    if (location.pathname === '/system/device' && (group === 'display' || group === 'navigation')) {
      navigate(group === 'display' ? '/system' : '/system/navigation', { replace: true, scroll: false });
    }
  });

  return (
    <div class="cw-page system-page system-task-page">
      <DetailHeader title={t(item()?.title ?? 'setupGroup')} back="#/system" backClass="system-back"
        backLabel={t('systemBackToList')} />
      <Show when={location.pathname !== '/system/device'} fallback={<DeviceSettings />}>
        <ul class="system-list preference-list">
          <NavigationRows />
        </ul>
      </Show>
    </div>
  );
}
