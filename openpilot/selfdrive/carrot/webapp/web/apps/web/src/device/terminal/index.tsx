import { lazy, Loading, Show } from 'solid-js';
import { Spinner } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';
import { RecoveryActions } from './recovery';

function Unavailable(props: { locale: Locale }) {
  return (
    <div class="cw-page terminal-unavailable" data-terminal="unsupported">
      <h1 class="cw-page-head__title">{labels[props.locale].title}</h1>
      <p role="status">{labels[props.locale].unsupported}</p>
      <RecoveryActions locale={props.locale} />
    </div>
  );
}

export function TerminalView(props: { locale: Locale; features: Capabilities }) {
  // A missing chunk must not interrupt the navigation shell. A later visit retries.
  const Workspace = lazy(() => import('./workspace').catch(() => ({ default: Unavailable })));
  const supported = () => supportsFeature(props.features, 'terminal_status') && supportsFeature(props.features, 'terminal_stream');
  return (
    <Show when={supported()} fallback={<Unavailable locale={props.locale} />}>
      <Loading fallback={<p role="status"><Spinner size="sm" /> {labels[props.locale].connecting}</p>}>
        <Workspace locale={props.locale} support={supportsFeature(props.features, 'support_stream')} />
      </Loading>
    </Show>
  );
}
