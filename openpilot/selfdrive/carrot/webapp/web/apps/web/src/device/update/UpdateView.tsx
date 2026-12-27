import { createSignal, Show } from 'solid-js';
import { Toast } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { SystemActionRow, SystemRowContent } from '@/shared/ui/system-row';
import { gitToolsPath } from '../menus';
import { AdvancedGit } from './AdvancedGit';
import { createRunning, createSummary, short, type SystemSource } from './describe';
import { labels } from './labels';
import { UpdatePolicy } from './policy';
import { RebootDialog } from './RebootDialog';
import { ReleaseCard } from './ReleaseCard';
import type { UpdateSource } from './source';
import { createUpdateTools } from './tools';
import './update.css';

export function UpdateView(props: {
  source: UpdateSource; systemSource: SystemSource; locale: Locale; features: Capabilities | undefined; advanced: boolean;
}) {
  const { report, busy, state, canApply, change } = props.source;
  const t = () => labels[props.locale];
  const running = createRunning(props.systemSource, props.source, () => props.locale);
  const summary = createSummary(props.source, () => running().restart, () => props.locale);
  const toast = createToast();
  const [rebooting, setRebooting] = createSignal(false);
  let root: HTMLDivElement | undefined;

  const tools = createUpdateTools({
    source: props.source, summary, get locale() { return props.locale; }, notify: toast.show,
    ready: () => Boolean(root?.isConnected) && !document.querySelector('dialog[open]'),
    status: () => root?.querySelector<HTMLElement>('[data-status]'),
    opener: tool => root?.querySelector<HTMLElement>('.device-update__' + tool),
  });
  const { openTool } = tools;
  const detached = () => canApply() && state() === 'detached';
  const reboot = () => running().restart && supportsFeature(props.features, 'preview_power')
    && supportsFeature(props.features, 'apply_power') ? () => setRebooting(true) : undefined;
  return (
    <div ref={root} class="device-update" data-state={state()} data-outcome={change()?.outcome}>
      <Show when={props.advanced} fallback={<>
        <ReleaseCard source={props.source} summary={summary} locale={props.locale}
          install={tools.installable() ? () => tools.install() : undefined} retryInstall={() => void tools.retryInstall()}
          goBack={detached() ? () => openTool('branches') : undefined} reboot={reboot()} />
        <Show when={state() !== 'unsupported'}>
          <ul class="system-list maintenance-tools">
            <SystemActionRow class="device-update__branches" title={t().branches} disabled={busy() || !report()}
              status={report() && (report()!.upstream ?? report()!.branch ?? t().noBranch)} loading={state() === 'loading'} onClick={() => openTool('branches')} />
            <SystemActionRow class="device-update__history" title={t().history} disabled={!report()}
              status={report() && short(report()!.head)} loading={state() === 'loading'} onClick={() => openTool('history')} />
            <li>
              <a class="system-row system-row--link" href={gitToolsPath}>
                <SystemRowContent title={t().advanced} status={tools.repository()} />
              </a>
            </li>
          </ul>
        </Show>
        <UpdatePolicy locale={props.locale} features={props.features} blocked={report()?.blocked} />
      </>}>
        <AdvancedGit maintain={tools.choose} source={props.source} systemSource={props.systemSource} running={running} summary={summary}
          locale={props.locale} features={props.features} repository={tools.repository()} open={openTool}
          idle={!tools.tool()} notify={toast.show} reboot={reboot()} />
      </Show>
      <tools.Dialogs />
      <Show when={rebooting()}>
        <RebootDialog locale={props.locale} features={props.features} notify={toast.show} onClose={() => setRebooting(false)} />
      </Show>
      <Toast message={toast.message()} />
    </div>
  );
}
