import { Button } from '@carrot/ui';
import { Show, createMemo, onSettled } from 'solid-js';
import { useNavigate } from '@solidjs/router';
import { localeLabel, t, type MessageKey } from '@/shared/i18n';
import { BrandLockup } from '@/shared/ui/Brand';
import { ThemeToggle } from '@/shared/ui/ThemeToggle';
import {
  SummaryRow,
  introApi,
  replayIntro,
  type PresetId,
} from '@/features/intro';

function presetKey(value: PresetId | null): MessageKey | null {
  switch (value) {
    case 'radar_long':
      return 'control.radarLong';
    case 'camera_long':
      return 'control.cameraLong';
    case 'stock':
      return 'control.stock';
    default:
      return null;
  }
}

/** Review the local result before leaving the intro app. */
export default function DrivePlaceholder() {
  const navigate = useNavigate();
  const summary = createMemo(() => introApi.getLastApplied());
  let heading: HTMLHeadingElement | undefined;

  onSettled(() => {
    heading?.focus({ preventScroll: true });
    document.title = `${summary() ? t('drive.title') : t('drive.previewEnd')} · ${t('appName')}`;
  });

  const replay = async () => {
    await replayIntro();
    navigate('/intro');
  };

  return (
    <div class="placeholder">
      <header class="placeholder__top">
        <BrandLockup label={t('common.logoAlt')} class="placeholder__brand" />
        <ThemeToggle />
      </header>
      <main class="placeholder__main">
        <section class="intro-step placeholder__step">
          <header class="intro-step__head">
            <h1
              class="intro-title"
              tabindex="-1"
              ref={(element) => {
                heading = element;
              }}
            >
              {summary() ? t('drive.title') : t('drive.previewEnd')}
            </h1>
            <p class="intro-lead">{t('drive.body')}</p>
          </header>

          <Show when={summary()}>
            <div class="intro-block">
              <p class="intro-label">{t('drive.summaryHeading')}</p>
              <dl class="intro-summary">
                <SummaryRow label={t('review.labelLanguage')} value={localeLabel(summary()!.locale)} />
                <Show
                  when={summary()!.restored}
                  fallback={
                    <>
                      <SummaryRow label={t('review.labelCar')} value={summary()!.carFullName ?? ''} />
                      <Show when={summary()!.hda !== null}>
                        <SummaryRow
                          label={t('review.labelHda')}
                          value={summary()!.hda === 1 ? 'HDA2' : 'HDA1'}
                        />
                      </Show>
                      <Show when={presetKey(summary()!.preset)}>
                        {(key) => <SummaryRow label={t('review.labelControl')} value={t(key())} />}
                      </Show>
                    </>
                  }
                >
                  <SummaryRow
                    label={t('review.labelBackup')}
                    value={summary()!.restored?.fileName ?? ''}
                  />
                </Show>
              </dl>
            </div>
          </Show>

          <div class="placeholder__actions">
            <Button variant="primary"
              onClick={() => window.location.assign('../../web/dist/#/drive')}>
              {t('drive.open')}
            </Button>
            <Button variant="secondary" onClick={() => void replay()}>
              {t('drive.replay')}
            </Button>
            <Button
              variant="secondary"
              onClick={() => navigate('/intro?preview=1')}
            >
              {t('drive.preview')}
            </Button>
          </div>
        </section>
      </main>
    </div>
  );
}
