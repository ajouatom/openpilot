import { IconButton, IconMoon, IconSun } from '@carrot/ui';
import { Show } from 'solid-js';
import { t } from '@/shared/i18n';
import { theme, toggleTheme } from '@/shared/theme';

export function ThemeToggle() {
  const label = () => (theme() === 'dark' ? t('common.themeToLight') : t('common.themeToDark'));
  return (
    <IconButton class="intro-theme-toggle" label={label()} onClick={toggleTheme}>
      <Show when={theme() === 'dark'} fallback={<IconMoon />}>
        <IconSun />
      </Show>
    </IconButton>
  );
}
