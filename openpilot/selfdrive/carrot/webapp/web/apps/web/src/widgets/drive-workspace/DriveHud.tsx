import { Show } from 'solid-js';
import { IconAlert } from '@carrot/ui';
import type { DriveTelemetry } from '@/entities/drive-state';
import { t } from '@/shared/i18n';

export interface DriveHudProps {
  telemetry: DriveTelemetry;
  /** Optional status label shown above the speed cluster (for example "Live"). */
  status?: string;
  variant?: 'live' | 'replay';
}

export function DriveHud(props: DriveHudProps) {
  const telemetry = () => props.telemetry;
  const modeLabel = () =>
    telemetry().driveMode === 'cruise' ? t('driveModeCruise') : t('driveModeManual');

  return (
    <div class="drive-hud" data-variant={props.variant ?? 'live'}>
      <section class="drive-hud__cluster" aria-label={t('driveHudLabel')}>
        <Show when={props.status}>
          <span class="drive-hud__status">
            <span class="drive-hud__status-mark" aria-hidden="true" />
            {props.status}
          </span>
        </Show>
        <div class="drive-hud__speed-row">
          <strong class="drive-hud__speed-value">{telemetry().speedKph}</strong>
          <span class="drive-hud__speed-unit">{t('driveSpeedUnit')}</span>
        </div>
        <dl class="drive-hud__stats">
          <div class="drive-hud__stat">
            <dt>{t('driveSetSpeed')}</dt>
            <dd>
              {telemetry().setSpeedKph} {t('driveSpeedUnit')}
            </dd>
          </div>
          <div class="drive-hud__stat">
            <dt>{t('driveGap')}</dt>
            <dd>{telemetry().followingGapSec.toFixed(1)} s</dd>
          </div>
          <div class="drive-hud__stat">
            <dt>{t('driveGear')}</dt>
            <dd>{telemetry().gear}</dd>
          </div>
        </dl>
      </section>

      <div class="drive-hud__side">
        <div
          class="drive-hud__limit"
          aria-label={`${t('driveSpeedLimit')} ${telemetry().speedLimitKph} ${t('driveSpeedUnit')}`}
        >
          <span class="drive-hud__limit-label">{t('driveSpeedLimit')}</span>
          <strong class="drive-hud__limit-value">{telemetry().speedLimitKph}</strong>
        </div>
        <span class="drive-hud__chip">{modeLabel()}</span>
      </div>

      <Show when={telemetry().alert}>
        {(alert) => (
          <div class="drive-hud__alert" data-tone={alert().tone} role="status">
            <IconAlert class="cw-icon cw-icon--sm" />
            <span>{alert().code === 'gap' ? t('driveAlertGap') : t('driveAlertSpeed')}</span>
          </div>
        )}
      </Show>
    </div>
  );
}
