import { useLocation } from '@solidjs/router';
import { Badge } from '@carrot/ui';
import { DestinationPicker } from '@/features/select-destination';
import { t } from '@/shared/i18n';
import { DetailHeader } from '@/shared/ui/detail-header';
import './navigation.css';

export function NavigationPage() {
  const location = useLocation();
  const system = () => location.query.from === 'system';

  return (
    <div class="cw-page destination-page">
      <DetailHeader class="destination-heading" title={t('destinationMenu')}
        back={system() ? '#/system/diagnostics' : '#/drive'} backLabel={system() ? t('destinationBack') : t('navDrive')}>
        <Badge>{t('destinationPreview')}</Badge>
      </DetailHeader>
      <DestinationPicker billing={location.query.billing === '1'} />
    </div>
  );
}
