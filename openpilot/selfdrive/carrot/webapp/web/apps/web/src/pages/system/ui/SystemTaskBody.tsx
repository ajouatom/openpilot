import { Show } from 'solid-js';
import type { SystemActivityEntry, SystemCatalog, SystemLabel, SystemTaskId } from '@/entities/system';
import { BackupBody } from './BackupBody';
import { ModelsBody } from './ModelsBody';
import { UpdateBody, DangerBody } from './MaintenanceBody';
import { DiagnosticsBody } from './DiagnosticsBody';

export interface SystemConfirmRequest {
  title: SystemLabel;
  body: SystemLabel;
  message: SystemLabel;
  /** Append the localized irreversible-action warning after the description. */
  suffix?: boolean;
  verb?: SystemLabel;
  run?: () => void;
}

export type SystemSimulationHandler = (
  message: SystemLabel,
  result?: Pick<SystemActivityEntry, 'action' | 'log' | 'progress'>,
) => void;

interface SystemTaskBodyProps {
  gitTools?: boolean;
  taskId: SystemTaskId;
  catalog: SystemCatalog;
  onSimulate: SystemSimulationHandler;
  onConfirm: (request: SystemConfirmRequest) => void;
  onOpenDeviceInfo?: () => void;
}

export function SystemTaskBody(props: SystemTaskBodyProps) {
  return (
    <>
      <Show when={props.taskId === 'update'}>
        <UpdateBody
          gitTools={props.gitTools}
          detail={props.catalog.update}
          onSimulate={props.onSimulate}
          onConfirm={props.onConfirm}
        />
      </Show>
      <Show when={props.taskId === 'models'}>
        <ModelsBody />
      </Show>
      <Show when={props.taskId === 'backup'}>
        <BackupBody detail={props.catalog.backup} />
      </Show>
      <Show when={props.taskId === 'diagnostics'}>
        <DiagnosticsBody
          catalog={props.catalog}
          onOpenDeviceInfo={props.onOpenDeviceInfo}
        />
      </Show>
      <Show when={props.taskId === 'danger'}>
        <DangerBody detail={props.catalog.danger} onSimulate={props.onSimulate} onConfirm={props.onConfirm} />
      </Show>
    </>
  );
}
