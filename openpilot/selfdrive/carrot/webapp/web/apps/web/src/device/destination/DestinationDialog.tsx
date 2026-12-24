import { Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Dialog } from '@carrot/ui';
import { koShell, enShell, zhShell, type Locale } from '@/shared/lib/shell-copy';
import { DestinationView } from './index';
import { labels } from './labels';

const shell = { ko: koShell, en: enShell, 'zh-Hans': zhShell };

export function DestinationDialog(props: {
  open: boolean;
  billing: boolean;
  external: boolean;
  locale: Locale;
  features?: Capabilities;
  onSaved: () => void;
  onClose: () => void;
}) {
  return (
    <Show when={props.open}>
      <Dialog open wide class="destination-dialog" title={labels[props.locale].title}
        closeLabel={shell[props.locale].close} onClose={props.onClose}>
        <DestinationView locale={props.locale} features={props.features} billing={props.billing}
          external={props.external} onSaved={props.onSaved} />
      </Dialog>
    </Show>
  );
}
