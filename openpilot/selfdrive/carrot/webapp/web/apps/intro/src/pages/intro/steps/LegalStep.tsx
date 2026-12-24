import { Button } from '@carrot/ui';
import { onSettled } from 'solid-js';
import { useNavigate } from '@solidjs/router';
import { isHkgMaker } from '@/entities/car-catalog';
import { t } from '@/shared/i18n';
import { BackButton, car, hda, preset, restored } from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

export default function LegalStep() {
  const navigate = useNavigate();
  const headingRef = useHeadingFocus();

  onSettled(() => {
    if (restored()) return;
    const model = car();
    if (!model) {
      navigate('/intro', { replace: true });
      return;
    }
    if (isHkgMaker(model.maker) && hda() === null) {
      navigate('/intro/hda', { replace: true });
      return;
    }
    if (!preset()) navigate('/intro/control', { replace: true });
  });

  const goBack = () => {
    navigate(restored() ? '/intro/restore' : '/intro/control');
  };

  return (
    <section class="intro-step">
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('legal.title')}
        </h1>
      </header>

      <div class="intro-legal">
        <p>{t('legal.p1')}</p>
        <p>{t('legal.p2')}</p>
        <p>{t('legal.p3')}</p>
      </div>

      <div class="intro-actions intro-actions--split">
        <BackButton onClick={goBack} />
        <Button
          variant="primary"
          onClick={() => navigate('/intro/review')}
        >
          {t('legal.ack')}
        </Button>
      </div>
    </section>
  );
}
