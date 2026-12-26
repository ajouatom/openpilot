import { Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { useParams } from '@solidjs/router';
import { Toast } from '@carrot/ui';
import { ConfirmActionDialog } from '@/features/confirm-action';
import {
  isSystemTaskId,
  loadSystem,
  localizedLabel,
  recordSystemActivity,
  reloadSystem,
  systemCatalog,
  systemStatus,
  systemTaskHeading,
  type SystemCatalog,
} from '@/entities/system';
import { createToast } from '@/shared/lib/toast';
import { DetailHeader } from '@/shared/ui/detail-header';
import { locale, t } from '@/shared/i18n';
import { DeviceInfoDialog } from './ui/DeviceInfoDialog';
import { SystemTaskBody, type SystemConfirmRequest, type SystemSimulationHandler } from './ui/SystemTaskBody';
import { SystemErrorState, SystemLoadingState } from './ui/SystemState';
import '@/shared/ui/system-card';
import './system.css';

export function SystemTaskPage() {
  return <TaskScreen />;
}

export function AdvancedGitPage() {
  return <TaskScreen gitTools />;
}

function TaskScreen(props: { gitTools?: boolean }) {
  const params = useParams();
  const [confirmRequest, setConfirmRequest] = createSignal<SystemConfirmRequest | null>(null);
  const [deviceInfoOpen, setDeviceInfoOpen] = createSignal(false);
  const { message: toastMessage, show: showToast, clear: clearToast } = createToast();

  onSettled(() => {
    void loadSystem();
  });

  const taskId = () => {
    if (props.gitTools) return 'update';
    const value = (params as Record<string, unknown>).task;
    return typeof value === 'string' ? value : '';
  };
  const catalog = () => systemCatalog();
  const task = createMemo(() => systemTaskHeading(catalog(), taskId(), locale()));

  createEffect(
    () => taskId(),
    () => {
      setConfirmRequest(null);
      setDeviceInfoOpen(false);
      clearToast();
    },
  );

  const simulate: SystemSimulationHandler = (message, result) => {
    const id = taskId();
    recordSystemActivity(message, { ...result, taskId: isSystemTaskId(id) ? id : undefined, status: 'done' });
    showToast(localizedLabel(message, locale()));
  };

  const confirmTitle = () => {
    const request = confirmRequest();
    return request ? localizedLabel(request.title, locale()) : '';
  };
  const confirmVerb = () => {
    const verb = confirmRequest()?.verb;
    return verb ? localizedLabel(verb, locale()) : t('actionRun');
  };
  const confirmBody = () => {
    const request = confirmRequest();
    if (!request) return '';
    const base = localizedLabel(request.body, locale());
    return request.suffix ? `${base}${t('systemConfirmSuffix')}` : base;
  };
  const handleConfirm = () => {
    const request = confirmRequest();
    setConfirmRequest(null);
    if (!request) return;
    if (request.run) return request.run();
    simulate(request.message);
  };

  return (
    <div class="cw-page system-page system-task-page">
      <DetailHeader class="system-task-head" backClass="system-back" back={props.gitTools ? '#/system/update' : '#/system'}
        backLabel={props.gitTools ? task()?.name ?? t('systemTitle') : t('systemBackToList')}
        title={props.gitTools ? t('maintainAdvanced') : task()?.name ?? t('systemNotFoundTitle')} />
      <Show when={systemStatus() === 'error'}>
        <SystemErrorState onRetry={() => void reloadSystem()} />
      </Show>

      <Show when={systemStatus() !== 'error'}>
        <Show
          when={systemCatalog()}
          fallback={<SystemLoadingState />}
        >
          <Show
            when={task()}
            fallback={
              <>
                <section class="system-state">
                  <p class="system-state__hint">{t('systemNotFoundBody')}</p>
                  <a class="cw-btn cw-btn--secondary" href="#/system">
                    {t('systemBackToList')}
                  </a>
                </section>
              </>
            }
          >
            {(current) => (
              <>
                <SystemTaskBody
                  gitTools={props.gitTools}
                  taskId={current().id}
                  catalog={catalog() as SystemCatalog}
                  onSimulate={simulate}
                  onConfirm={setConfirmRequest}
                  onOpenDeviceInfo={() => {
                    clearToast();
                    setDeviceInfoOpen(true);
                  }}
                />
              </>
            )}
          </Show>
        </Show>
      </Show>

      <ConfirmActionDialog
        open={Boolean(confirmRequest())}
        title={confirmTitle()}
        body={confirmBody()}
        confirmLabel={confirmVerb()}
        cancelLabel={t('cancel')}
        onConfirm={handleConfirm}
        onClose={() => setConfirmRequest(null)}
      />
      <Show when={taskId() === 'diagnostics' && catalog()}>
        {(cat) => (
          <DeviceInfoDialog
            open={deviceInfoOpen()}
            groups={cat().deviceInfo}
            onClose={() => setDeviceInfoOpen(false)}
            onCopyStart={clearToast}
            onCopied={showToast}
          />
        )}
      </Show>
      <Toast message={toastMessage()} />
    </div>
  );
}
