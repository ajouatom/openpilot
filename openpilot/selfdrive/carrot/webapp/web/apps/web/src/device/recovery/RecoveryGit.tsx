import { Show, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { ActionMenu, Dialog, type ActionMenuItem } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createSystemSource } from '../system/source';
import type { Tool } from '../update/AdvancedGit';
import { createRunning, createSummary, short } from '../update/describe';
import { labels } from '../update/labels';
import { RebootDialog } from '../update/RebootDialog';
import { ReleaseCard } from '../update/ReleaseCard';
import { createUpdateSource } from '../update/source';
import { createSync } from '../update/sync';
import { createUpdateTools } from '../update/tools';
import { labels as page } from './labels';

/** Git works as it does on 7000: the same lists, questions and progress, opened from one menu. */
export function RecoveryGit(props: { locale: Locale; features: Capabilities | undefined; notice: (message: string) => void }) {
  const source = createUpdateSource(() => props.features);
  const { report, busy, state, canApply, canCheck, canListRemotes } = source;
  const t = () => labels[props.locale];
  const system = createSystemSource(() => props.features, () => undefined);
  const running = createRunning(system, source, () => props.locale);
  const summary = createSummary(source, () => running().restart, () => props.locale);
  const [release, setRelease] = createSignal(false);
  const [rebooting, setRebooting] = createSignal(false);
  let menu!: HTMLDivElement;
  const tools = createUpdateTools({
    source, summary, get locale() { return props.locale; }, notify: text => props.notice(text),
    ready: () => release(),
    status: () => document.querySelector<HTMLElement>('.recovery-release [data-status]'),
    opener: () => menu.querySelector<HTMLElement>('.cw-action-menu__trigger'),
  });
  const sync = createSync({ source, summary, get locale() { return props.locale; }, notify: text => props.notice(text) });
  const detached = () => canApply() && state() === 'detached';
  const reboot = () => running().restart && supportsFeature(props.features, 'preview_power')
    && supportsFeature(props.features, 'apply_power') ? () => setRebooting(true) : undefined;

  function open(tool: Tool) {
    setRelease(false);
    tools.openTool(tool);
  }
  const items = (): ActionMenuItem[] => {
    const locked = busy() || !report();
    return [
      { label: page[props.locale].update, onSelect: () => setRelease(true) },
      { label: t().branches, detail: report()?.upstream ?? report()?.branch ?? undefined, disabled: locked, separatorBefore: true, onSelect: () => open('branches') },
      { label: t().history, detail: report() && short(report()!.head), disabled: !report(), onSelect: () => open('history') },
      { label: t().repository, detail: tools.repository(), disabled: busy() || !canListRemotes(), separatorBefore: true, onSelect: () => open('repository') },
      { label: t().sync, detail: 'git sync', disabled: busy() || !canCheck(), onSelect: sync.ask },
      { label: t().confirm.cleanup.title, disabled: locked || !canApply() || !report()?.branch,
        onSelect: () => tools.choose('cleanup', report()!.head) },
      { label: t().confirm.repair.title, disabled: locked || !canApply(),
        onSelect: () => tools.choose('repair', report()!.head) },
      { label: t().undo, detail: 'git reset', disabled: locked || !canApply(), onSelect: () => open('undo') },
      { label: t().reset, disabled: locked || !canApply(), onSelect: () => open('reset') },
    ];
  };

  return <>
    <div ref={menu}>
      <ActionMenu triggerClass="system-terminal__reconnect" triggerText="Git" label="Git" menuLabel="Git" items={items()} />
    </div>
    <Show when={!tools.tool() && !release() && sync.task()}>
      <div class="recovery-job"><sync.Status /></div>
    </Show>
    <Show when={release()}>
      <Dialog open class="recovery-release" title={page[props.locale].update} closeLabel={t().close} onClose={() => setRelease(false)}>
        <ReleaseCard source={source} summary={summary} locale={props.locale}
          install={tools.installable() ? () => tools.install() : undefined} retryInstall={() => void tools.retryInstall()}
          goBack={detached() ? () => open('branches') : undefined} reboot={reboot()} />
      </Dialog>
    </Show>
    <tools.Dialogs />
    <sync.Confirm />
    <Show when={rebooting()}>
      <RebootDialog locale={props.locale} features={props.features} notify={props.notice} onClose={() => setRebooting(false)} />
    </Show>
  </>;
}
