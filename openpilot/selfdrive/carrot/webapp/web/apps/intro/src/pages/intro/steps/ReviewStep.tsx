import { Button } from '@carrot/ui';
import { Show, createSignal, onSettled } from 'solid-js';
import { useNavigate } from '@solidjs/router';
import { isHkgMaker } from '@/entities/car-catalog';
import { locale, localeLabel, t } from '@/shared/i18n';
import {
  BackButton,
  ErrorBanner,
  SummaryRow,
  applyIntro,
  car,
  clearPreview,
  hda,
  preset,
  preview,
  resetDraft,
  restored,
  type PresetId,
} from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

function presetTitle(value: PresetId | null): string {
  switch (value) {
    case 'radar_long':
      return t('control.radarLong');
    case 'camera_long':
      return t('control.cameraLong');
    case 'stock':
      return t('control.stock');
    default:
      return '';
  }
}

export default function ReviewStep() {
  const navigate = useNavigate();
  const headingRef = useHeadingFocus();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<string | null>(null);
  let applying = false;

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

  const changeCar = () => {
    const model = car();
    navigate(model ? `/intro/car?maker=${encodeURIComponent(model.maker)}&edit=1` : '/intro/car?edit=1');
  };

  const apply = async () => {
    if (applying || busy()) return;
    applying = true;
    setError(null);
    setBusy(true);
    try {
      const incomplete = await applyIntro();
      if (incomplete) {
        setError(incomplete.applied ? t('review.partialError', incomplete) : t('review.applyError'));
        return;
      }
      navigate('/drive', { replace: true });
    } catch {
      setError(t('review.applyError'));
    } finally {
      setBusy(false);
      applying = false;
    }
  };

  const closePreview = () => {
    resetDraft();
    clearPreview();
    navigate('/drive', { replace: true });
  };

  return (
    <section class="intro-step" aria-busy={busy() ? 'true' : 'false'}>
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('review.title')}
        </h1>
        <p class="intro-lead">{t('review.lead')}</p>
      </header>

      <dl class="intro-summary" inert={busy()}>
        <Show
          when={restored()}
          fallback={
            <>
              <SummaryRow
                label={t('review.labelLanguage')}
                value={localeLabel(locale())}
                onChange={() => navigate('/intro?edit=1')}
              />
              <SummaryRow label={t('review.labelCar')} value={car()?.fullName ?? ''} onChange={changeCar} />
              <Show when={isHkgMaker(car()?.maker)}>
                <SummaryRow
                  label={t('review.labelHda')}
                  value={hda() === 1 ? 'HDA2' : 'HDA1'}
                  onChange={() => navigate('/intro/hda?edit=1')}
                />
              </Show>
              <SummaryRow
                label={t('review.labelControl')}
                value={presetTitle(preset())}
                onChange={() => navigate('/intro/control?edit=1')}
              />
            </>
          }
        >
          <SummaryRow
            label={t('review.labelBackup')}
            value={restored()?.fileName ?? ''}
            onChange={() => navigate('/intro/restore?edit=1')}
          />
          <SummaryRow label={t('review.labelVehicleControl')} value={t('review.fromBackup')} />
        </Show>
      </dl>

      <Show when={restored()}>
        <p class="intro-note">{t('review.restoredNote')}</p>
      </Show>
      <Show when={!restored()}>
        <p class="intro-note">{t('review.applyNote')}</p>
      </Show>

      <ErrorBanner message={error()} />

      <div class="intro-actions intro-actions--split">
        <BackButton disabled={busy()} onClick={() => navigate('/intro/legal')} />
        <Show
          when={preview()}
          fallback={
            <Button
              variant="primary"
              disabled={busy()}
              onClick={() => void apply()}
            >
              {busy() ? t('review.applying') : t('review.applyCta')}
            </Button>
          }
        >
          <Button variant="primary" onClick={closePreview}>
            {t('review.previewDone')}
          </Button>
        </Show>
      </div>
    </section>
  );
}
