import { setDriveLayoutSettings, webSettings } from '@/entities/web-settings';
import { locale } from '@/shared/i18n';
import { DriveLayoutDialog as LayoutDialog, type DriveLayoutDialogProps as LayoutProps } from './presentation';

export type DriveLayoutDialogProps = Pick<LayoutProps, 'open' | 'activeOrientation' | 'onClose' | 'onReset'>;

export function DriveLayoutDialog(props: DriveLayoutDialogProps) {
  return (
    <LayoutDialog
      {...props}
      locale={locale()}
      settings={webSettings()}
      onChange={setDriveLayoutSettings}
    />
  );
}
