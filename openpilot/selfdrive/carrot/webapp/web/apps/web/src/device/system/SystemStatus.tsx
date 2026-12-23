import { createMemo, Show } from 'solid-js';
import type { SystemSnapshot } from '@carrot/protocol';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DeviceInfoDialog, DeviceStatusBar, type DeviceInfoGroup, type DeviceInfoRow } from '@/shared/ui/device-info';
import { labels } from './labels';
import type { createSystemSource } from './source';

function describe(data: SystemSnapshot, locale: Locale) {
  const t = labels[locale];
  const { identity, software, connectivity, runtime, failed_fields } = data;
  type Field = keyof typeof identity | keyof typeof software | keyof typeof connectivity | keyof typeof runtime | 'connectivity.state';
  const row = (id: Field, value: string | null | undefined, mono = false): DeviceInfoRow => {
    const failed = id !== 'state' && failed_fields.includes(id === 'connectivity.state' ? 'state' : id);
    const available = !failed && !!value?.trim();
    return {
      id, label: t[id], mono, available,
      sensitive: ['imei', 'dongle_id', 'hardware_serial', 'ipv4'].includes(id),
      value: failed ? t.failed : value?.trim() ? value : t.missing,
    };
  };
  const metric = (value: number | null | undefined, unit: string) =>
    runtime.state === 'live' && value != null
      ? value.toLocaleString(locale, { maximumFractionDigits: 1 }) + unit : null;
  const seconds = runtime.uptime_seconds;
  const uptime = row('uptime_seconds', seconds == null ? null : seconds < 60
    ? t.seconds(seconds) : t.uptime(Math.floor(seconds / 3600), Math.floor(seconds / 60) % 60));
  const dateTime = (timestamp: number) => {
    const date = new Date(timestamp * 1000);
    return Number.isFinite(date.getTime())
      ? date.toLocaleString(locale, { dateStyle: 'medium', timeStyle: 'short' }) : null;
  };
  const lastUpdate = software.last_update && (dateTime(Number(software.last_update)) ?? software.last_update);
  const bootTime = runtime.boot_time == null ? null : dateTime(runtime.boot_time);
  const version = row('version', software.version);
  const model = row('model', software.model);
  const summary = [{ ...version, label: t.software }, model, uptime];
  const groups: DeviceInfoGroup[] = [
    { id: 'identity', title: t.identity, rows: [
      row('device_type', identity.device_type), row('imei', identity.imei, true), row('dongle_id', identity.dongle_id, true),
      row('hardware_serial', identity.hardware_serial, true), row('position', identity.position),
    ] },
    { id: 'software', title: t.software, rows: [
      version, { ...model, label: t.bootModel }, row('branch', software.branch, true), row('commit', software.commit, true),
      row('commit_date', software.commit_date), row('last_update', lastUpdate),
    ] },
    { id: 'connectivity', title: t.connectivity, rows: [
      row('ipv4', connectivity.ipv4, true), row('sim_state', connectivity.sim_state),
      row('modem_version', connectivity.modem_version, true), row('carrier', connectivity.carrier),
      row('technology', connectivity.technology), row('connectivity.state', connectivity.state),
    ] },
    { id: 'runtime', title: t.runtime, rows: [
      uptime, row('boot_time', bootTime), row('state', t[runtime.state]),
      row('memory_usage_percent', metric(runtime.memory_usage_percent, '%')),
      row('free_space_percent', metric(runtime.free_space_percent, '%')),
      row('cpu_temp_c', metric(runtime.cpu_temp_c, ' °C')),
    ] },
  ];
  return { summary, groups };
}

export function SystemStatus(props: {
  locale: Locale; source: ReturnType<typeof createSystemSource>;
  infoOpen: boolean; showInfo: () => void; closeInfo: () => void;
}) {
  const t = () => labels[props.locale];
  const { result, retry } = props.source;
  const snapshot = createMemo(() => {
    const data = result();
    return typeof data === 'object' ? describe(data, props.locale) : undefined;
  });
  const status = () => (
    <>
      <Show when={result() === 'loading'}>
        <p class="cw-supporting-text" role="status"><Spinner size="sm" /> {t().loading}</p>
      </Show>
      <Show when={result() === 'unsupported'}>
        <p class="cw-supporting-text" role="status">{t().unsupported}</p>
      </Show>
      <Show when={result() === 'error'}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().error}</p>
          <Button size="sm" variant="secondary" onClick={retry}>{t().retry}</Button>
        </div>
      </Show>
    </>
  );
  return (
    <Show when={snapshot()} fallback={
      <Show when={props.infoOpen} fallback={status()}>
        <Dialog open backBehavior="route" title={t().title} closeLabel={t().close} onClose={props.closeInfo}>
          {status()}
        </Dialog>
      </Show>
    }>{data =>
      <>
        <DeviceStatusBar title={t().title} rows={data().summary} onOpen={props.showInfo} />
        <Show when={props.infoOpen}>
          <DeviceInfoDialog open backBehavior="route" groups={data().groups} labels={t()} onClose={props.closeInfo} />
        </Show>
      </>
    }</Show>
  );
}
