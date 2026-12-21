import { Button, IconCheck } from '@carrot/ui';
import { Show, createEffect, createSignal } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { formatNumber, t } from '@/shared/i18n';
import { IconUpload } from '@/shared/ui/icons';
import {
  BackButton,
  ErrorBanner,
  introApi,
  restored,
  selectRestored,
} from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

export default function RestoreStep() {
  const navigate = useNavigate();
  const location = useLocation();
  const headingRef = useHeadingFocus();
  const editing = () => location.query.edit === '1';
  const leave = () => navigate(editing() ? '/intro/review' : '/intro');
  const [selected, setSelected] = createSignal(restored());
  const advance = () => {
    const backup = selected();
    if (!backup || busy()) return;
    selectRestored(backup);
    navigate(editing() ? '/intro/review' : '/intro/legal');
  };
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal(false);
  const [dragging, setDragging] = createSignal(false);
  let fileInput!: HTMLInputElement;
  let resultPanel: HTMLDivElement | undefined;
  let previous = selected();
  createEffect(selected, (result) => {
    // Do not steal focus if the user moved on while the file was loading.
    if (result && result !== previous && document.activeElement === document.body) {
      resultPanel?.focus();
    }
    previous = result;
  });

  const handleFile = async (file: File | null | undefined) => {
    if (!file || busy()) return;
    setError(false);
    setBusy(true);
    try {
      const result = await introApi.restoreFile(file);
      setSelected(result);
    } catch {
      setError(true);
    } finally {
      setBusy(false);
    }
  };

  const openPicker = () => {
    if (!busy()) fileInput?.click();
  };

  return (
    <section class="intro-step" aria-busy={busy() ? 'true' : 'false'}>
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('restore.title')}
        </h1>
        <p class="intro-lead">{t('restore.lead')}</p>
      </header>

      <Show
        when={selected()}
        fallback={
          <>
            <div
              class={`intro-dropzone${dragging() ? ' is-dragging' : ''}`}
              onDragOver={(event) => {
                event.preventDefault();
                if (!busy()) setDragging(true);
              }}
              onDragLeave={() => setDragging(false)}
              onDrop={(event) => {
                event.preventDefault();
                setDragging(false);
                void handleFile(event.dataTransfer?.files?.[0]);
              }}
            >
              <span class="intro-dropzone__icon" aria-hidden="true">
                <IconUpload />
              </span>
              <p class="intro-dropzone__title">{t('restore.dropTitle')}</p>
              <p class="intro-dropzone__hint">{t('restore.fileHint')}</p>
              <div class="intro-dropzone__action">
                <span class="intro-dropzone__or" aria-hidden="true">
                  {t('restore.dropOr')}
                </span>
                <Button variant="secondary" disabled={busy()} onClick={openPicker}>
                  {busy() ? t('restore.checking') : t('restore.chooseFile')}
                </Button>
                <Button variant="ghost" disabled={busy()}
                  onClick={() => void handleFile(introApi.sampleFile())}>
                  {t('restore.sample')}
                </Button>
              </div>
            </div>
            <ErrorBanner message={error() ? t('restore.invalid') : null} />
            <div class="intro-actions">
              <BackButton onClick={leave} />
            </div>
          </>
        }
      >
        <div class="intro-restored" role="status" tabindex="-1" ref={(element) => { resultPanel = element; }}>
          <span class="intro-restored__icon" aria-hidden="true">
            <IconCheck />
          </span>
          <div class="intro-restored__body">
            <p class="intro-label">{t('restore.restoredLabel')}</p>
            <p class="intro-restored__file">{selected()?.fileName}</p>
            <p class="intro-restored__count">
              {t('restore.restoredCount', { n: formatNumber(selected()?.count ?? 0) })}
            </p>
          </div>
        </div>
        <ErrorBanner message={error() ? t('restore.invalid') : null} />
        <div class="intro-actions intro-actions--split">
          <BackButton onClick={leave} />
          <div class="intro-actions__primary">
            <Button variant="secondary" disabled={busy()} onClick={openPicker}>
              {busy() ? t('restore.checking') : t('restore.chooseAnother')}
            </Button>
            <Button
              variant="primary"
              disabled={busy()}
              onClick={advance}
            >
              {t('common.continue')}
            </Button>
          </div>
        </div>
      </Show>

      <input
        ref={(element) => {
          fileInput = element;
        }}
        type="file"
        accept="application/json,.json"
        class="sr-only"
        tabindex="-1"
        aria-hidden="true"
        onChange={(event) => {
          const file = event.currentTarget.files?.[0] ?? null;
          event.currentTarget.value = '';
          void handleFile(file);
        }}
      />
    </section>
  );
}
