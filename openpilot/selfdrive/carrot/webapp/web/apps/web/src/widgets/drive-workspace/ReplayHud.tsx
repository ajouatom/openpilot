import type { DriveTelemetry } from '@/entities/drive-state';
import { locale, t } from '@/shared/i18n';
import clusterFont from '@artwork/fonts/KaiGenGothicKR-Bold.ttf?url';
import { ReplayHudView } from './ReplayHudView';

export interface ReplayHudProps {
  telemetry: DriveTelemetry;
  /** Recording time (HH:mm:ss). Never substitute the viewer's local clock. */
  clock?: string;
  /** Centered, object-fit: contain video in the same viewport. */
  video?: HTMLVideoElement;
  class?: string;
}

export function ReplayHud(props: ReplayHudProps) {
  return (
    <ReplayHudView {...props} locale={locale()} fontUrl={clusterFont}
      labels={{
        hud: t('driveHudLabel'), set: t('driveSetSpeed'), limit: t('driveSpeedLimit'),
        gear: t('driveGear'), gap: t('driveGap'),
      }} />
  );
}
