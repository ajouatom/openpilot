import { useNavigate } from '@solidjs/router';
import { Button } from '@carrot/ui';
import { t } from '@/shared/i18n';
import './not-found.css';

export function NotFoundPage() {
  const navigate = useNavigate();
  return (
    <section class="not-found">
      <h1 class="not-found__title">{t('notFoundTitle')}</h1>
      <p class="not-found__body">{t('notFoundBody')}</p>
      <Button variant="primary" onClick={() => navigate('/settings')}>
        {t('notFoundAction')}
      </Button>
    </section>
  );
}
