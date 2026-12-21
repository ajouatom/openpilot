import { useLocation, useNavigate } from '@solidjs/router';
import { For, Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { VehiclePicker } from '@/features/vehicle-settings';
import { maintenanceTag, maintenanceAvailable } from '@/entities/maintenance';
import { IconChevronRight, Toast } from '@carrot/ui';
import {
  localizedLabel,
  loadSystem,
  reloadSystem,
  systemCatalog,
  systemStatus,
  systemSummaries,
  maintenanceIds,
  supportIds,
  systemPreferences,
  type SystemTaskSummary,
} from '@/entities/system';
import { currentVehicle } from '@/entities/vehicle';
import { createToast } from '@/shared/lib/toast';
import { SystemLinkRow } from './ui/SystemLinkRow';
import { locale, t } from '@/shared/i18n';
import { useUptimeLabel } from '@/features/diagnostic-report';
import { DeviceInfoDialog } from './ui/DeviceInfoDialog';
import { SystemErrorState, SystemLoadingState } from './ui/SystemState';
import './system.css';

function SystemTaskRow(props: { task: Omit<SystemTaskSummary, 'id' | 'status'> & { id: string; status?: string } }) {
  return <SystemLinkRow path={'/system/' + props.task.id} title={props.task.name}
    detail={props.task.description} status={props.task.status} />;
}

export function SystemPage() {
  const location = useLocation();
  const navigate = useNavigate();
  const [infoOpen, setInfoOpen] = createSignal(false);
  const [vehicleOpen, setVehicleOpen] = createSignal(false);
  const { message: toastMessage, show: showToast, clear: clearToast } = createToast();
  const openVehicleDialog = () => setVehicleOpen(true);
  createEffect(() => location.query.panel, (panel) => {
    setVehicleOpen(panel === 'vehicle');
    setInfoOpen(panel === 'info');
  });
  function closePanel() {
    setVehicleOpen(false);
    setInfoOpen(false);
    if (location.query.panel) navigate('/system', { replace: true });
  }

  onSettled(() => {
    void loadSystem();
  });

  const summaries = createMemo(() => {
    const catalog = systemCatalog();
    return catalog ? systemSummaries(catalog, locale()).map((task) => task.id === 'update' ? {
      ...task, status: maintenanceAvailable() || catalog.updateAvailable ? t('pendingUpdate') : maintenanceTag(),
    } : task) : [];
  });
  const summaryById = (id: string) => summaries().find((task) => task.id === id);
  const maintainTasks = createMemo(() =>
    maintenanceIds.map((id) => summaryById(id)).filter(Boolean) as SystemTaskSummary[],
  );
  const supportTasks = createMemo(() =>
    supportIds.map((id) => summaryById(id)).filter(Boolean) as SystemTaskSummary[],
  );
  const uptime = useUptimeLabel();
  const deviceStatus = createMemo(() => {
    const catalog = systemCatalog();
    if (!catalog) return [];
    return catalog.deviceStatus.filter((row) => row.id !== 'thermal').map((row) => ({
      id: row.id,
      label: localizedLabel(row.label, locale()),
      value: row.id === 'software' ? maintenanceTag() : localizedLabel(row.value, locale()),
    })).concat({ id: 'uptime', label: t('depthBoot'), value: uptime() });
  });

  return (
    <div class="cw-page system-page">
      <header class="cw-page-head system-head">
        <div class="cw-page-head__main">
          <h1 class="cw-page-head__title system-title">{t('systemTitle')}</h1>
        </div>
      </header>

      <Show when={systemStatus() === 'error'}>
        <SystemErrorState onRetry={() => void reloadSystem()} />
      </Show>

      <Show when={systemStatus() !== 'error'}>
        <Show when={systemCatalog()} fallback={<SystemLoadingState overview />}>
          {(catalog) => (
            <>
              <button
                type="button"
                class="system-status-bar"
                aria-labelledby="system-status-values system-info-label"
                aria-haspopup="dialog"
                onClick={() => {
                  clearToast();
                  setInfoOpen(true);
                }}
              >
                <span id="system-info-label" hidden>{t('systemDeviceInfoTitle')}</span>
                <span id="system-status-values" class="system-status-strip">
                  <For each={deviceStatus()}>
                    {(row) => (
                      <span class="system-status-cell">
                        <span class="system-status-label">{row.label}</span>
                        <span class="system-status-value">{row.value}</span>
                      </span>
                    )}
                  </For>
                </span>
                <IconChevronRight
                  class="cw-icon cw-icon--sm system-status-bar__chevron"
                  aria-hidden="true"
                />
              </button>

              <div class="system-grid">
                <section class="system-card" aria-labelledby="system-maintain-title">
                  <h2 id="system-maintain-title" class="cw-section-title system-card__title">{t('systemGroupMaintain')}</h2>
                  <ul class="system-card__list" aria-label={t('systemGroupMaintain')}>
                    <For each={maintainTasks()}>{(task) => <SystemTaskRow task={task} />}</For>
                  </ul>
                </section>

                <section class="system-card" aria-labelledby="system-support-title">
                  <h2 id="system-support-title" class="cw-section-title system-card__title">
                    {t('systemGroupSupport')}
                  </h2>
                  <ul class="system-card__list" aria-label={t('systemGroupSupport')}>
                    <For each={supportTasks()}>{(task) => <SystemTaskRow task={task} />}</For>
                  </ul>
                </section>

                <section class="system-card system-card--setup" aria-labelledby="system-setup-title">
                  <h2 id="system-setup-title" class="cw-section-title system-card__title">
                    {t('setupGroup')}
                  </h2>
                  <ul class="system-card__list" aria-label={t('setupGroup')}>
                    <li>
                      <button
                        type="button"
                        class="system-row system-row--link system-row--button system-row--vehicle"
                        aria-haspopup="dialog"
                        onClick={openVehicleDialog}
                      >
                        <span class="system-row__copy">
                          <strong class="system-row__title">{t('appVehicle')}</strong>
                          <span class="cw-supporting-text system-row__desc">{t('systemVehicleDesc')}</span>
                        </span>
                        <span class="system-row__side">{currentVehicle().name}</span>
                        <IconChevronRight class="cw-icon cw-icon--sm system-row__chevron" aria-hidden="true" />
                      </button>
                    </li>
                    <For each={systemPreferences}>{(item) => (
                      <SystemLinkRow path={item.path} title={t(item.title)} detail={t(item.detail)} />
                    )}</For>
                  </ul>
                </section>
              </div>

              <DeviceInfoDialog
                open={infoOpen()}
                groups={catalog().deviceInfo}
                onClose={closePanel}
                onCopyStart={clearToast}
                onCopied={showToast}
              />

              <VehiclePicker open={vehicleOpen()} onClose={closePanel} />
            </>
          )}
        </Show>
      </Show>

      <Toast message={toastMessage()} />
    </div>
  );
}
