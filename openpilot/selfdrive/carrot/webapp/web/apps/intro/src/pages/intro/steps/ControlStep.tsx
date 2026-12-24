import { Button } from '@carrot/ui';
import { For, createSignal, onSettled } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { isHkgMaker } from '@/entities/car-catalog';
import { t, type MessageKey } from '@/shared/i18n';
import {
  BackButton,
  OptionCard,
  car,
  preset,
  restored,
  selectPreset,
  type PresetId,
} from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

const OPTIONS: readonly { id: PresetId; titleKey: MessageKey; descKey: MessageKey }[] = [
  { id: 'radar_long', titleKey: 'control.radarLong', descKey: 'control.radarLongDesc' },
  { id: 'camera_long', titleKey: 'control.cameraLong', descKey: 'control.cameraLongDesc' },
  { id: 'stock', titleKey: 'control.stock', descKey: 'control.stockDesc' },
];

export default function ControlStep() {
  const navigate = useNavigate();
  const location = useLocation();
  const headingRef = useHeadingFocus();
  const [choice, setChoice] = createSignal(preset());
  const editing = () => location.query.edit === '1';

  onSettled(() => {
    const model = car();
    if (!model) {
      navigate(restored() ? '/intro/legal' : '/intro/car', { replace: true });
    }
  });

  const goBack = () => {
    if (editing()) {
      navigate('/intro/review');
      return;
    }
    const model = car();
    if (model && isHkgMaker(model.maker)) navigate('/intro/hda');
    else navigate(model ? `/intro/car?maker=${encodeURIComponent(model.maker)}` : '/intro/car');
  };

  const goNext = () => {
    const value = choice();
    if (value === null) return;
    selectPreset(value);
    navigate(editing() ? '/intro/review' : '/intro/legal');
  };

  return (
    <section class="intro-step">
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('control.title')}
        </h1>
        <p class="intro-lead">{t('control.lead')}</p>
      </header>

      <div class="intro-options" role="group" aria-label={t('control.title')}>
        <For each={OPTIONS}>
          {(option) => (
            <OptionCard
              title={t(option.titleKey)}
              description={t(option.descKey)}
              active={choice() === option.id}
              pressed={choice() === option.id}
              onSelect={() => setChoice(option.id)}
            />
          )}
        </For>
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
