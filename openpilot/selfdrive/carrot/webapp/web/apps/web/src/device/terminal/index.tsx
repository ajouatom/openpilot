import { createEffect, createSignal, lazy, Loading, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';
import type { Owner } from './owner-socket';
import './unavailable.css';

function Unavailable(props: { locale: Locale }) {
  return (
    <div class="cw-page terminal-unavailable" data-terminal="unsupported">
      <h1 class="cw-page-head__title">{labels[props.locale].title}</h1>
      <p role="status">{labels[props.locale].unsupported}</p>
    </div>
  );
}

let failed = false;
const open = () => import('./workspace').catch(() => {
  failed = true;
  return { default: Unavailable };
});
/** Reads the terminal's code ahead, so that its first visit opens without a wait. */
export const readTerminalAhead = () => { void import('./workspace').catch(() => undefined); };

/** Stays in the page after its first visit. The next one shows the same screen at once. */
export function TerminalView(props: { shown: boolean; locale: Locale; features: Capabilities; owner: Owner }) {
  // A missing chunk must not interrupt the navigation shell. A later visit retries.
  const [visit, setVisit] = createSignal({ Workspace: lazy(open) });
  createEffect(() => props.shown, shown => {
    if (!shown || !failed) return;
    failed = false;
    setVisit({ Workspace: lazy(open) });
  });
  const supported = () => supportsFeature(props.features, 'terminal_status') && supportsFeature(props.features, 'terminal_stream');
  return (
    <div class="terminal-page" hidden={!props.shown}>
      <Show when={supported()} fallback={<Unavailable locale={props.locale} />}>
        <Show keyed when={visit()}>{({ Workspace }) =>
          <Loading fallback={<p class="terminal-opening" role="status">{labels[props.locale].connecting}</p>}>
            <Workspace shown={props.shown} locale={props.locale} features={props.features}
              support={supportsFeature(props.features, 'support_stream')} owner={props.owner}
              commands={supportsFeature(props.features, 'terminal_commands') && supportsFeature(props.features, 'run_terminal_command')} />
          </Loading>
        }</Show>
      </Show>
    </div>
  );
}
