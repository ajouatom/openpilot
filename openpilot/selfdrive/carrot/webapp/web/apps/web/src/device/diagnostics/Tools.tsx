import { Show } from 'solid-js';
import { Dynamic } from '@solidjs/web';
import { supportsFeature } from '@carrot/protocol';
import { Clock } from './Clock';
import { Console } from './Console';
import { Tmux } from './Tmux';
import { labels } from './labels';
import type { PanelProps } from './shared';

const tools = {
  'system-console': { feature: 'run_diagnostic', view: Console },
  'tmux-capture': { feature: 'capture_tmux', view: (props: PanelProps) => <Tmux {...props} send={false} /> },
  'tmux-send': { feature: 'capture_tmux', view: (props: PanelProps) => <Tmux {...props} send /> },
  'time-sync': { feature: 'read_clock', view: Clock },
} as const;

export function DiagnosticTools(props: PanelProps & { tool: keyof typeof tools }) {
  return (
    <Show keyed when={props.features}>{features =>
      <Show when={supportsFeature(features, tools[props.tool].feature)} fallback={
        <p role="status" data-reason="unsupported">{labels[props.locale].unsupported}</p>
      }><Dynamic component={tools[props.tool].view} features={features} locale={props.locale} /></Show>
    }</Show>
  );
}
