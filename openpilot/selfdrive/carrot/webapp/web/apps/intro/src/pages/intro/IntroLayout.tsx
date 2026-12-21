import { SkipLink } from '@carrot/ui';
import { createEffect, createMemo, Show, onSettled } from 'solid-js';
import type { RouteSectionProps } from '@solidjs/router';
import { useLocation, useNavigate } from '@solidjs/router';
import { badgeUrl, emblemLinePaperUrl } from '@/shared/brand';
import { t, type MessageKey } from '@/shared/i18n';
import { BrandLockup } from '@/shared/ui/Brand';
import { ThemeToggle } from '@/shared/ui/ThemeToggle';
import {
  enablePreview,
  flowSteps,
  introApi,
  normalizePath,
  preview,
} from '@/features/intro';

const TITLE_KEYS: Readonly<Record<string, MessageKey>> = {
  '/intro': 'welcome.title',
  '/intro/restore': 'restore.title',
  '/intro/car': 'car.title',
  '/intro/hda': 'hda.title',
  '/intro/control': 'control.title',
  '/intro/legal': 'legal.title',
  '/intro/review': 'review.title',
};

export default function IntroLayout(props: RouteSectionProps) {
  const location = useLocation();
  const navigate = useNavigate();

  const progress = createMemo(() => {
    const steps = flowSteps(location.pathname);
    const path = normalizePath(location.pathname);
    const index = steps.findIndex((step) => step.path === path);
    return { current: index >= 0 ? index + 1 : 1, total: steps.length };
  });

  const titleKey = createMemo<MessageKey>(() => TITLE_KEYS[normalizePath(location.pathname)] ?? 'welcome.title');

  createEffect(
    () => `${t(titleKey())} · ${t('appName')}`,
    (title) => {
      document.title = title;
    },
  );

  onSettled(() => {
    const wantsPreview = location.query.preview === '1' || preview();
    if (wantsPreview) enablePreview();
    // A device that already finished setup goes straight to the landing
    // placeholder unless the intro is being previewed.
    if (!wantsPreview && introApi.isDemoCompleted()) {
      navigate('/drive', { replace: true });
    }
  });

  return (
    <div class="intro-shell">
      <SkipLink targetId="intro-main" label={t('common.skipToContent')} />
      <aside class="intro-stage">
        <img
          class="intro-stage__glyph"
          src={emblemLinePaperUrl}
          alt=""
          aria-hidden="true"
          width="818"
          height="591"
          draggable={false}
        />
        <img
          class="intro-stage__badge"
          src={badgeUrl}
          alt={t('common.logoAlt')}
          width="1024"
          height="1024"
          draggable={false}
        />
      </aside>
      <div class="intro-panel">
        <header class="intro-top">
          <BrandLockup label={t('common.logoAlt')} class="intro-brand" />
          <div class="intro-top__meta">
            <Show when={preview()}>
              <span class="intro-preview">{t('common.preview')}</span>
            </Show>
            <span
              class="intro-progress"
              role="progressbar"
              aria-valuemin="0"
              aria-valuenow={progress().current}
              aria-valuemax={progress().total}
              aria-label={t('common.progressLabel', { current: progress().current, total: progress().total })}
            >
              {progress().current} / {progress().total}
            </span>
            <ThemeToggle />
          </div>
        </header>
        <main class="intro-main" id="intro-main" tabindex="-1" aria-label={t(titleKey())}>
          <div class="intro-content">{props.children}</div>
        </main>
      </div>
    </div>
  );
}
