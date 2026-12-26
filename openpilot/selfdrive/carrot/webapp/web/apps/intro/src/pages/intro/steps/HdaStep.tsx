import { Button } from '@carrot/ui';
import { createSignal, onSettled } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { isHkgMaker } from '@/entities/car-catalog';
import { t } from '@/shared/i18n';
import {
  BackButton,
  OptionCard,
  car,
  hda,
  selectHda,
} from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

export default function HdaStep() {
  const navigate = useNavigate();
  const location = useLocation();
  const headingRef = useHeadingFocus();
  const [choice, setChoice] = createSignal(hda());
  const editing = () => location.query.edit === '1';

  onSettled(() => {
    const model = car();
    if (!model) {
      navigate('/intro/car', { replace: true });
      return;
    }
    if (!isHkgMaker(model.maker)) navigate('/intro/control', { replace: true });
  });

  const goBack = () => {
    if (editing()) {
      navigate('/intro/review');
      return;
    }
    const model = car();
    navigate(model ? `/intro/car?maker=${encodeURIComponent(model.maker)}` : '/intro/car');
  };

  const goNext = () => {
    const value = choice();
    if (value === null) return;
    selectHda(value);
    navigate(editing() ? '/intro/review' : '/intro/control');
  };

  return (
    <section class="intro-step">
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('hda.title')}
        </h1>
        <p class="intro-lead">{t('hda.lead', { car: car()?.fullName ?? '' })}</p>
      </header>

      <div class="intro-options" role="group" aria-label={t('hda.title')}>
        <OptionCard
          title={t('hda.hda1')}
          description={t('hda.hda1Desc')}
          active={choice() === 0}
          pressed={choice() === 0}
          onSelect={() => setChoice(0)}
        />
        <OptionCard
          title={t('hda.hda2')}
          description={t('hda.hda2Desc')}
          active={choice() === 1}
          pressed={choice() === 1}
          onSelect={() => setChoice(1)}
        />
      </div>

      <div class="intro-actions intro-actions--split">
        <BackButton onClick={goBack} />
        <Button variant="primary" disabled={choice() === null} onClick={goNext}>
          {t('common.next')}
        </Button>
      </div>
    </section>
  );
}
