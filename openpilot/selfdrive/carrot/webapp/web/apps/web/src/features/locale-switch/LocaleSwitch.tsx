import { SegmentedControl } from '@carrot/ui';
import { LOCALES, locale, setLocale, t, type Locale } from '@/shared/i18n';

export function LocaleSwitch() {
  return (
    <SegmentedControl
      ariaLabel={t('localeLabel')}
      size="sm"
      value={locale()}
      options={LOCALES.map((item) => ({ value: item.id, label: item.name }))}
      onChange={(value) => setLocale(value as Locale)}
    />
  );
}
