import { SegmentedControl } from '@carrot/ui';
import { t } from '@/shared/i18n';
import { setThemeMode, themeMode, type ThemeMode } from '@/shared/theme';

export function ThemeSwitch() {
  const options = () => [
    { value: 'system', label: t('themeSystem') },
    { value: 'light', label: t('themeLight') },
    { value: 'dark', label: t('themeDark') },
  ];

  return (
    <SegmentedControl
      ariaLabel={t('themeLabel')}
      size="sm"
      value={themeMode()}
      options={options()}
      onChange={(value) => setThemeMode(value as ThemeMode)}
    />
  );
}
