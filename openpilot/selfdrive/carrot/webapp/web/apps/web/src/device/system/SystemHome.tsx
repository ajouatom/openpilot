import { For, Show } from 'solid-js';
import type { Capabilities, SystemSnapshot } from '@carrot/protocol';
import type { createVehicleSource } from '@carrot/device-entry';
import { Toast } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { SystemCard } from '@/shared/ui/system-card';
import { SystemRowContent } from '@/shared/ui/system-row';
import { systemGroups, type Menu, type SystemMenuKey } from '../menus';
import { powerActionCount } from '../power';
import { short } from '../update/describe';
import type { Accelerator } from './accelerator';
import { labels } from './labels';
import type { createSystemSource } from './source';
import { StatusSkeleton, SystemStatus } from './SystemStatus';

function health(data: SystemSnapshot, locale: Locale) {
  const t = labels[locale];
  if (data.failed_fields.length) return t.failedCount(data.failed_fields.length);
  return data.runtime.state === 'live' ? t.healthy : t[data.runtime.state];
}

export function SystemHome(props: {
  locale: Locale; t: (key: Menu['labelKey']) => string; features: Capabilities | undefined;
  source: ReturnType<typeof createSystemSource>; vehicle: ReturnType<typeof createVehicleSource>;
  accelerator: Accelerator | undefined; updateLabel?: string;
  /** The page still looks for the server. */
  starting: boolean;
  infoOpen: boolean; showInfo: () => void; closeInfo: () => void;
}) {
  const t = () => labels[props.locale];
  const toast = createToast();
  const snapshot = () => {
    const data = props.source.result();
    return typeof data === 'object' ? data : undefined;
  };
  // Every value comes from the device. An unread one stays blank or says so.
  const status = (key: SystemMenuKey) => {
    const data = snapshot();
    switch (key) {
      case 'update': return props.updateLabel ?? (data && (data.software.commit ? short(data.software.commit) : t().missing));
      case 'models': return props.accelerator && t().accelerator(props.accelerator.kind, props.accelerator.connected);
      case 'diagnostics': return data && health(data, props.locale);
      case 'danger': return t().items(powerActionCount);
      case 'appVehicle': {
        if (props.vehicle.status() === 'error') return t().failed;
        const vehicle = props.vehicle.snapshot();
        return vehicle && (vehicle.selected || vehicle.fingerprint || t().noVehicle);
      }
    }
  };
  const loading = (key: SystemMenuKey) => {
    if (key === 'appVehicle') return props.starting || props.vehicle.status() === 'loading';
    return (key === 'update' || key === 'diagnostics') && (props.starting || props.source.result() === 'loading');
  };
  return (
    <>
      <Show when={props.features} fallback={<Show when={props.starting}><StatusSkeleton locale={props.locale} /></Show>}>
        <SystemStatus source={props.source} locale={props.locale} infoOpen={props.infoOpen}
          showInfo={() => { toast.clear(); props.showInfo(); }} closeInfo={props.closeInfo} copied={toast.show} />
      </Show>
      <div class="system-grid">
        <For each={systemGroups}>{group =>
          <SystemCard title={props.t(group.title)} setup={group.title === 'setupGroup'}>
            <For each={group.items}>{item =>
              <li>
                <a class={['system-row system-row--link', { 'system-row--vehicle': item.labelKey === 'appVehicle' }]}
                  href={item.href} aria-haspopup={item.labelKey === 'appVehicle' ? 'dialog' : undefined}>
                  <SystemRowContent title={props.t(item.labelKey)} detail={t().details[item.labelKey]}
                    status={status(item.labelKey)} loading={loading(item.labelKey)} />
                </a>
              </li>
            }</For>
          </SystemCard>
        }</For>
      </div>
      <Toast message={toast.message()} />
    </>
  );
}
