import { Button, IconCheck } from '@carrot/ui';
import { For } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { badgeUrl } from '@/shared/brand';
import { LOCALES, locale, setLocale, t, type Locale } from '@/shared/i18n';
import { IconArrowRight } from '@/shared/ui/icons';
import { introApi, preview, resetDraft, restored } from '@/features/intro';
import { useHeadingFocus } from '../useHeadingFocus';

export default function WelcomeStep() {
  const navigate = useNavigate();
  const location = useLocation();
  const headingRef = useHeadingFocus();
  const editing = () => location.query.edit === '1';

  const chooseLanguage = (id: Locale) => {
    if (locale() === id) return;
    setLocale(id);
  };

  const goNext = () => {
    if (!preview()) void introApi.setLanguage(locale()).catch(() => {});
    if (!editing() && restored()) resetDraft();
    navigate(editing() ? '/intro/review' : '/intro/car');
  };

  return (
    <section class="intro-step intro-welcome">
      <div class="intro-welcome__badge" aria-hidden="true">
        <img src={badgeUrl} alt="" width="1024" height="1024" draggable={false} />
      </div>
      <header class="intro-step__head">
        <h1 class="intro-title" tabindex="-1" ref={headingRef}>
          {t('welcome.title')}
        </h1>
        <p class="intro-lead">{t('welcome.lead')}</p>
      </header>
      <div class="intro-block">
        <p class="intro-label" id="intro-language-label">
          {t('welcome.languageLabel')}
        </p>
        <div class="intro-lang-grid" role="group" aria-labelledby="intro-language-label">
          <For each={LOCALES}>
            {(item) => (
              <button
                type="button"
                lang={item.id}
                aria-pressed={locale() === item.id ? 'true' : 'false'}
                class={`intro-lang${locale() === item.id ? ' is-active' : ''}`}
                onClick={() => chooseLanguage(item.id)}
              >
                <span class="intro-lang__name">{item.name}</span>
                <span class="intro-lang__check" aria-hidden="true">
                  <IconCheck class="cw-icon--sm" />
                </span>
              </button>
            )}
          </For>
        </div>
      </div>
      <div class="intro-actions intro-actions--split">
        <Button
          variant="ghost" class="intro-restore-link"
          onClick={() => navigate(editing() ? '/intro/restore?edit=1' : '/intro/restore')}
        >
          <span>{t('welcome.restore')}</span>
          <IconArrowRight class="cw-icon--sm" />
        </Button>
        <Button variant="primary" onClick={goNext}>
          {t('common.next')}
        </Button>
      </div>
    </section>
  );
}
