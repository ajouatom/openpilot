import { For, Show, createEffect, createSignal, onCleanup } from 'solid-js';
import { UpdatePreferences } from '@/features/web-preferences';
import { Button, Checkbox, Dialog, ProgressBar, SelectField, Skeleton } from '@carrot/ui';
import { LoadingRegion } from '@/shared/ui/loading';
import { gitToolsPath } from '@/shared/navigation';
import {
  branchList, changeHead, changeRemote, checkUpdate, checkout, commitPageSize, gitLog, installedCommit, lastUpdate,
  failNextUpdate, setFailNextUpdate, maintenanceAvailable, maintenanceTag, repositoryChoices, resetChanges, syncBranches, updateSummary, worktree,
} from '@/entities/maintenance';
import { localizedLabel, recordSystemActivity, restartMockDevice, type SystemAction, type SystemCatalog, type SystemLabel } from '@/entities/system';
import { locale, t, translatedLabels, type MessageKey } from '@/shared/i18n';
import type { SystemConfirmRequest, SystemSimulationHandler } from './SystemTaskBody';
import { SystemActionRow, SystemLinkRow } from './SystemLinkRow';
import { BranchChoices, CommitHistory, ReleaseChanges } from './GitDetails';
import './maintenance.css';

interface Handlers {
  onConfirm: (request: SystemConfirmRequest) => void;
  onSimulate: SystemSimulationHandler;
}

const local = (label: SystemLabel) => localizedLabel(label, locale());

function copy(key: MessageKey): SystemLabel {
  const [ko, en, zh] = translatedLabels(key);
  return { ko, en, 'zh-Hans': zh };
}

function withTarget(label: SystemLabel, value: string): SystemLabel {
  return { ko: label.ko + ' · ' + value, en: label.en + ' · ' + value, 'zh-Hans': label['zh-Hans'] + ' · ' + value };
}

interface Task {
  action: string;
  source?: string;
  title: SystemLabel;
  message?: SystemLabel;
  confirm?: Omit<SystemConfirmRequest, 'message' | 'title' | 'run'>;
  apply?: () => void;
}

// Snapshot the simulated result before applying a new head changes the revision range.
function operationLog(action: string) {
  if (action === 'git_log') return gitLog().commits.slice(0, commitPageSize).map(item => item.hash + ' ' + item.message).join('\n');
  if (!['check', 'git_pull'].includes(action)) return;
  const { before, after, commits } = updateSummary();
  return [before + ' → ' + after, ...commits.map(item => item.hash + ' ' + item.message)].join('\n');
}

// Changes commit only at completion, so cancellation and unmount are safe.
function createJob(props: Handlers, taskId: 'update' | 'danger') {
  const [fail, setFail] = taskId === 'update' ? [failNextUpdate, setFailNextUpdate] as const : createSignal(false);
  const [job, setJob] = createSignal<{
    task: Task;
    status: 'running' | 'done' | 'failed' | 'cancelled';
    progress: number;
  } | null>(null);
  const busy = () => job()?.status === 'running';
  let timer: number | undefined;
  onCleanup(() => window.clearInterval(timer));

  function start(task: Task) {
    if (busy()) return;
    const shouldFail = fail();
    setFail(false);
    let progress = 0;
    setJob({ task, status: 'running', progress });
    timer = window.setInterval(() => {
      progress += 25;
      if (!shouldFail && progress < 100) {
        setJob({ task, status: 'running', progress });
        return;
      }
      window.clearInterval(timer);
      if (shouldFail) {
        setJob({ task, status: 'failed', progress: 0 });
        recordSystemActivity(task.title, { taskId, action: task.action, progress: 0,
          status: 'failed', error: t('maintainError') });
        return;
      }
      const result = { action: task.action, progress, log: operationLog(task.action) };
      task.apply?.();
      setJob({ task, status: 'done', progress });
      // The release panel already reports check and installation results inline.
      if (task.message && task.source !== 'check' && task.source !== 'install') props.onSimulate(task.message, result);
      else recordSystemActivity(task.message ?? task.title, { taskId, ...result, status: 'done' });
    }, 200);
  }

  function request(task: Task) {
    if (busy()) return;
    if (!task.confirm) return start(task);
    props.onConfirm({
      ...task.confirm, title: task.title, message: task.message ?? task.title, run: () => start(task),
    });
  }

  function cancel() {
    const active = job();
    if (!active || !busy()) return;
    window.clearInterval(timer);
    setJob({ ...active, status: 'cancelled' });
  }

  return { busy, request, job, cancel, fail, setFail, clear: () => setJob(null) };
}

function JobStatus(props: { controller: ReturnType<typeof createJob> }) {
  const ctrl = props.controller;
  let status: HTMLParagraphElement | undefined;
  // A disabled action or a removed cancel button can leave focus on the document.
  // Preserve any focus the user has moved elsewhere while the job was running.
  createEffect(() => ctrl.job()?.status, state => {
    if (!state) return;
    const frame = requestAnimationFrame(() => {
      if (status?.isConnected && document.activeElement === document.body) status.focus();
    });
    return () => cancelAnimationFrame(frame);
  });
  return (
    <Show when={ctrl.job()}>
      {(job) => (
        <div class="maintenance-stack" data-job={job().task.action} data-status={job().status}>
          <p ref={status} role="status" tabindex="-1" class="cw-supporting-text">
            {local(job().task.title)} · {t(({ running: 'maintainRunning', done: 'maintainDone',
              failed: 'maintainError', cancelled: 'maintainCancelled' } as const)[job().status])}
          </p>
          <Show when={ctrl.busy()}>
            <ProgressBar value={job().progress} ariaLabel={local(job().task.title)} />
            <Button size="sm" onClick={ctrl.cancel}>{t('maintainCancel')}</Button>
          </Show>
          <Show when={job().status === 'failed'}>
            <Button size="sm" onClick={() => ctrl.request(job().task)}>{t('maintainRetry')}</Button>
          </Show>
          <Show when={job().status === 'done'}>
            <Show when={job().task.action === 'rebuild_all'}><p>{t('maintainBuild')}</p></Show>
            <Show when={job().task.action === 'reset_calib'}><p>{t('maintainCalibration')}</p></Show>
          </Show>
        </div>
      )}
    </Show>
  );
}

function ReleasePanel(props: {
  actions: SystemCatalog['update']['actions'];
  controller: ReturnType<typeof createJob>;
  choose: (item: SystemAction) => void;
}) {
  const ctrl = props.controller;
  const job = () => props.actions.some(item => item.id === ctrl.job()?.task.source) ? ctrl.job() : null;
  const running = () => job()?.status === 'running';
  const failed = () => job()?.status === 'failed';
  const check = () => props.actions.find(item => item.id === 'check')!;
  const active = () => maintenanceAvailable() ? props.actions.find(item => item.id === 'install')! : check();
  const version = () => t('maintainVersion', { version: maintenanceTag() });
  const title = () => {
    if (running()) return t(job()?.task.source === 'check' ? 'maintainChecking' : 'maintainInstalling');
    const result = lastUpdate();
    if (!result || !maintenanceAvailable()) return version();
    return result.version === maintenanceTag() ? t('pendingUpdate') : t('maintainAvailable', { version: result.version });
  };
  const subtitle = () => {
    if (failed()) return t('maintainFailed');
    if (job()?.status === 'cancelled') return t('maintainCancelled');
    if (maintenanceAvailable()) return version();
    if (lastUpdate()) return t(lastUpdate()?.updated ? 'maintainRestart' : 'maintainCurrent');
    return '';
  };

  let actions: HTMLDivElement | undefined;
  createEffect(() => job()?.status, state => {
    if (!state) return;
    const frame = requestAnimationFrame(() => {
      if (document.activeElement === document.body) {
        actions?.querySelector<HTMLButtonElement>('.maintain-check, button:last-child')?.focus({ preventScroll: true });
      }
    });
    return () => cancelAnimationFrame(frame);
  });

  return (
    <section class="system-list maintenance-release" aria-labelledby="maintenance-version"
      data-job={job()?.task.action} data-status={job()?.status}>
      <div class="system-row maintenance-release__row">
        <div class="system-row__copy" role="status">
          <h2 id="maintenance-version" class="cw-section-title">{title()}</h2>
          <Show when={running()} fallback={<Show when={subtitle()}><p class="cw-supporting-text">{subtitle()}</p></Show>}>
            <ProgressBar value={job()?.progress ?? 0} ariaLabel={title()} />
          </Show>
        </div>
        <Show when={lastUpdate()?.updated && lastUpdate()}>
          {result => <ReleaseChanges result={result()} />}
        </Show>
        <div ref={actions} class="system-actions">
          <Show when={running()}>
            <Button size="sm" onClick={ctrl.cancel}>{t('maintainCancel')}</Button>
          </Show>
          <Show when={failed()}>
            <Button size="sm" variant="ghost" onClick={ctrl.clear}>{t('cancel')}</Button>
            <Button size="sm" variant="primary" onClick={() => ctrl.request(job()!.task)}>{t('maintainRetry')}</Button>
          </Show>
          <Show when={!running() && !failed()}>
            <Show when={maintenanceAvailable()}>
              <Button size="sm" variant="ghost" class="maintain-check" disabled={ctrl.busy()}
                onClick={() => props.choose(check())}>
                {t('maintainRecheck')}
              </Button>
            </Show>
            <Button size="sm" variant="primary" class={'maintain-' + active().id}
              disabled={ctrl.busy()} aria-haspopup={maintenanceAvailable() ? 'dialog' : undefined}
              onClick={() => props.choose(active())}>
              {lastUpdate() && !maintenanceAvailable() ? t('maintainRecheck') : local(active().label)}
            </Button>
          </Show>
        </div>
      </div>
    </section>
  );
}

export function UpdateBody(props: Handlers & { detail: SystemCatalog['update']; gitTools?: boolean }) {
  const ctrl = createJob(props, 'update');
  const [tool, setTool] = createSignal<SystemAction>();
  const needsList = (item: SystemAction) => ['git-log', 'switch-branch', 'reset-repo'].includes(item.id);
  const [panel, setPanel] = createSignal<SystemAction>();
  const [mode, setMode] = createSignal('hard');
  const [repository, setRepository] = createSignal(branchList().remote_urls.origin);
  const [add, setAdd] = createSignal(false);
  const modeOptions = () => [
    { value: 'hard', label: t('maintainHard') },
    { value: 'mixed', label: t('maintainMixed') },
    { value: 'soft', label: t('maintainSoft') },
  ];

  // Retry is scoped to the exact target reviewed in the confirmation dialog.
  function editTarget<T>(set: (value: T) => void, value: T) {
    if (ctrl.job()?.status === 'failed') ctrl.clear();
    set(value);
  }

  function mutate(item: SystemAction, action: string, body: SystemLabel, value: string, apply: () => void) {
    const verb = item.id === 'git-log' ? copy('maintainCommit') :
      action === 'git_remote_add' ? copy('maintainAdd') : item.label;
    ctrl.request({
      action, source: item.id,
      title: item.confirm?.title ?? verb,
      message: item.id === 'git-log' ? withTarget(copy('maintainApplied'), value) : item.message,
      confirm: { body: withTarget(body, value), verb },
      apply: () => {
        apply();
        setPanel(undefined);
        setTool(undefined);
      },
    });
  }

  function choose(item: SystemAction) {
    switch (item.id) {
      case 'check':
        ctrl.request({ action: 'check', source: item.id, title: item.label, message: item.message,
          apply: checkUpdate });
        break;
      case 'install': {
        const result = updateSummary();
        mutate(item, 'git_pull', copy('maintainDiscard'), result.version + ' · ' + result.after, () => changeHead(result.after));
        break;
      }
      case 'git-sync':
        mutate(item, 'git_sync', item.confirm!.body, branchList().upstream, syncBranches);
        break;
      case 'git-reset':
      case 'change-repo':
        setPanel(item);
        setAdd(false);
        setRepository(branchList().remote_urls.origin);
        break;
      default: {
        const action = item.id === 'git-log' ? 'git_log' :
          item.id === 'reset-repo' ? 'git_reset_repo_fetch' : 'git_branch_list';
        ctrl.request({ action, source: item.id, title: item.label, apply: () => setPanel(item) });
      }
    }
  }

  const toolStatus = (id: string) => {
    if (id === 'switch-branch') return branchList().upstream;
    if (id === 'git-log') return installedCommit();
    if (id === 'change-repo') return branchList().remote_urls.origin;
  };
  function closeTool() {
    ctrl.cancel();
    if (ctrl.job()?.status === 'failed') ctrl.clear();
    setTool(undefined);
    setPanel(undefined);
  }

  function openTool(item: SystemAction) {
    if (ctrl.busy()) return;
    if (item.id !== 'git-sync') {
      ctrl.clear();
      setTool(item);
    }
    choose(item);
  }

  // When a list replaces the loading controls, keep keyboard focus in its dialog.
  let panelRoot: HTMLDivElement | undefined;
  createEffect(panel, item => {
    if (!item || !needsList(item)) return;
    const frame = requestAnimationFrame(() => {
      const dialog = panelRoot?.closest('dialog');
      if (dialog?.open && (document.activeElement === document.body || document.activeElement === dialog)) {
        panelRoot?.querySelector<HTMLElement>('.maintenance-history__search [role="status"], button:enabled')?.focus({ preventScroll: true });
      }
    });
    return () => cancelAnimationFrame(frame);
  });

  return (
    <>
      <Show when={!props.gitTools} fallback={
        <div class="maintenance-stack">
          <h2 class="cw-section-title">{branchList().upstream}</h2>
          <p class="cw-supporting-text">{t('maintainChanges', worktree())}</p>
        </div>
      }>
        <ReleasePanel controller={ctrl} actions={props.detail.actions} choose={choose} />
      </Show>

      <ul class="system-list maintenance-tools">
        <For each={props.gitTools ? props.detail.advanced : props.detail.quick}>{item => (
          <SystemActionRow class={'maintain-' + item.id} title={local(item.label)}
            status={toolStatus(item.id) ?? item.command}
            disabled={ctrl.busy() && !tool()} onClick={() => openTool(item)} />
        )}</For>
        <Show when={!props.gitTools}>
          <SystemLinkRow path={gitToolsPath} title={t('maintainAdvanced')} status={branchList().remote_urls.origin} />
        </Show>
        <Show when={props.gitTools && !tool() && ctrl.job() && ctrl.job()?.status !== 'done'}>
          <li class="maintenance-feedback"><JobStatus controller={ctrl} /></li>
        </Show>
      </ul>
      <Show when={props.gitTools} fallback={<UpdatePreferences />}>
        <details class="maintenance-simulation">
          <summary class="cw-supporting-text">{t('maintainSim')}</summary>
          <Checkbox checked={ctrl.fail()} disabled={ctrl.busy()} onChange={ctrl.setFail}
            label={t('maintainFail')} description={t('maintainLocal')} />
        </details>
      </Show>

      <Dialog open={Boolean(tool())} wide={tool()?.id === 'git-log'} title={<Show keyed when={tool()}>{item => local(item.label)}</Show>}
        class={'maintenance-git' + (tool()?.id === 'git-log' ? ' maintenance-git--history' :
          tool() && needsList(tool()!) ? ' maintenance-git--branches' : '')}
        closeLabel={t('close')} onClose={closeTool}>
        <div class="maintenance-stack">
          <Show when={tool() && ctrl.job()?.status !== 'done'}>
            <Show when={!panel() && ctrl.busy()} fallback={<JobStatus controller={ctrl} />}>
              <div class="maintenance-stack" data-job={ctrl.job()?.task.action} data-status="running">
                <LoadingRegion label={t('systemLoading')}>
                  <div class="maintenance-stack" aria-hidden="true">
                    <Skeleton shape="text" />
                    <Skeleton shape="text" />
                    <Skeleton shape="text" />
                  </div>
                </LoadingRegion>
                <Button size="sm" onClick={closeTool}>{t('maintainCancel')}</Button>
              </div>
            </Show>
          </Show>
          <Show keyed when={panel()}>
            {item => (
              <div ref={panelRoot} class="maintenance-stack maintenance-panel">
                <Show when={item.id === 'git-reset'}>
                  <p class="cw-supporting-text">{t('maintainChanges', worktree())}</p>
                  <SelectField label={t('maintainMode')} value={mode()} options={modeOptions()}
                    disabled={ctrl.busy()} onChange={value => editTarget(setMode, value)} />
                  <Button disabled={ctrl.busy()} class="maintain-git_reset" onClick={() => {
                    const selected = mode();
                    mutate(item, 'git_reset', item.confirm!.body, selected + ' HEAD', () => resetChanges(selected));
                  }}>{local(item.confirm!.title)}</Button>
                </Show>
                <Show when={item.id === 'git-log'}>
                  <CommitHistory busy={ctrl.busy()} onRestore={hash =>
                    mutate(item, 'git_reset', copy('maintainDiscard'), hash, () => changeHead(hash))} />
                </Show>
                <Show when={item.id === 'switch-branch' || item.id === 'reset-repo'}>
                  <BranchChoices reset={item.id === 'reset-repo'} busy={ctrl.busy()}
                    onChoose={ref => {
                      const reset = item.id === 'reset-repo';
                      mutate(item, reset ? 'git_reset_repo_checkout' : 'git_checkout',
                        item.confirm?.body ?? copy('maintainCheckout'), ref, () => checkout(ref, reset));
                    }} />
                </Show>
                <Show when={item.id === 'change-repo'}>
                  <For each={branchList().remotes}>{name => <p>{name} · {branchList().remote_urls[name]}</p>}</For>
                  <SelectField label={t('maintainRemote')} value={repository()} disabled={ctrl.busy()}
                    options={repositoryChoices.map(value => ({ value, label: value }))}
                    onChange={value => editTarget(setRepository, value)} />
                  <Checkbox label={t('maintainAdd')} checked={add()} disabled={ctrl.busy()} onChange={value => editTarget(setAdd, value)} />
                  <Button disabled={ctrl.busy() || branchList().remote_urls[add() ? 'upstream' : 'origin'] === repository()}
                    class="maintain-remote" onClick={() => {
                      const name = add() ? 'upstream' : 'origin';
                      const url = repository();
                      mutate(item, add() ? 'git_remote_add' : 'git_remote_set',
                        copy('maintainReplace'), name + ' · ' + url, () => changeRemote(name, url));
                    }}>{add() ? t('maintainAdd') : local(item.label)}</Button>
                </Show>
              </div>
            )}
          </Show>
        </div>
      </Dialog>
    </>
  );
}

const dangerActions: Record<string, string> = {
  'delete-videos': 'delete_all_videos',
  'delete-logs': 'delete_all_logs',
  'reset-calibration': 'reset_calib',
  'rebuild-all': 'rebuild_all',
};

export function DangerBody(props: Handlers & {
  detail: SystemCatalog['danger'];
}) {
  const ctrl = createJob(props, 'danger');
  return (
    <div class="system-action-groups">
      <div class="maintenance-stack">
        <Checkbox checked={ctrl.fail()} disabled={ctrl.busy()} onChange={ctrl.setFail}
          label={t('maintainFail')} description={t('maintainLocal')} />
        <JobStatus controller={ctrl} />
      </div>
      <For each={props.detail.groups}>
        {(group) => (
          <section class="system-action-group" aria-labelledby={`system-group-${group.id}`}>
            <h2 id={`system-group-${group.id}`} class="cw-section-label">
              {localizedLabel(group.title, locale())}
            </h2>
            <ul class="system-list">
              <For each={group.rows}>
                {(row) => {
                  const title = () => localizedLabel(row.title, locale());
                  const verb = () => localizedLabel(row.verb, locale());
                  return (
                    <li class="system-row system-row--action">
                      <span class="system-row__copy">
                        <strong class="system-row__title">{title()}</strong>
                        <span class="cw-supporting-text system-row__desc">{localizedLabel(row.description, locale())}</span>
                      </span>
                      <Button
                        variant="secondary"
                        aria-label={title() === verb() ? title() : `${verb()} · ${title()}`}
                        aria-haspopup="dialog"
                        size="sm"
                        disabled={ctrl.busy()}
                        onClick={() => ctrl.request({
                          action: dangerActions[row.id] ?? row.id,
                          apply: row.id === 'reboot' ? restartMockDevice : undefined,
                          confirm: { body: row.description, verb: row.verb, suffix: true },
                          title: row.title,
                          message: row.message,
                        })}
                      >
                        {verb()}
                      </Button>
                    </li>
                  );
                }}
              </For>
            </ul>
          </section>
        )}
      </For>
    </div>
  );
}
