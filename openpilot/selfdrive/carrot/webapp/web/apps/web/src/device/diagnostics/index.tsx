import { Show } from 'solid-js';
import { supportsFeature } from '@carrot/protocol';
import { Clock } from './Clock';
import { Console, Report } from './Console';
import { Tmux } from './Tmux';
import { labels } from './labels';
import type { PanelProps } from './shared';
import './styles.css';

type Tool = 'system-console' | 'tmux-capture' | 'tmux-send' | 'time-sync';

export function DiagnosticTools(props: PanelProps & { tool: Tool }) {
  return (
    <div class="device-diagnostics app-prefs-sheet" data-diagnostic={props.tool}>
      <Show keyed when={props.tool}>{tool =>
        <Show keyed when={props.features}>{features => {
          const console = tool === 'system-console' && supportsFeature(features, 'run_diagnostic');
          const report = tool === 'system-console' && supportsFeature(features, 'diagnostic_report');
          const clock = tool === 'time-sync' && supportsFeature(features, 'read_clock');
          const tmux = (tool === 'tmux-capture' || tool === 'tmux-send') && supportsFeature(features, 'capture_tmux');
          return <>
            <Show when={!console && !report && !clock && !tmux}>
              <p role="status" data-reason="unsupported">{labels[props.locale].unsupported}</p>
            </Show>
            <Show when={console}><Console features={features} locale={props.locale} /></Show>
            <Show when={report}><Report features={features} locale={props.locale} /></Show>
            <Show when={clock}><Clock features={features} locale={props.locale} /></Show>
            <Show when={tmux}><Tmux features={features} locale={props.locale} /></Show>
          </>;
        }}</Show>
      }</Show>
    </div>
  );
}
