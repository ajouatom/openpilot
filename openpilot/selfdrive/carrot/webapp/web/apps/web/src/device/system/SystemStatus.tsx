import { createMemo, Show } from 'solid-js';
import type { SystemSnapshot } from '@carrot/protocol';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DeviceInfoDialog, DeviceStatusBar, DeviceStatusSkeleton, type DeviceInfoGroup, type DeviceInfoRow } from '@/shared/ui/device-info';
import { LoadingRows } from '@/shared/ui/loading';
import { short } from '../update/describe';
import { labels } from './labels';
import type { createSystemSource } from './source';

function describe(data: SystemSnapshot, locale: Locale) {
  const t = labels[locale];
  const { identity, software, connectivity, runtime, failed_fields } = data;
  type Field = Exclude<keyof typeof identity, 'device_type'> | Exclude<keyof typeof software, 'commit_date' | 'version'> | keyof typeof connectivity | keyof typeof runtime;
  const row = (id: Field, value: string | null | undefined, mono = false): DeviceInfoRow => {
    const failed = id !== 'state' && failed_fields.includes(id);
    const available = !failed && !!value?.trim();
    return {
      id, label: t[id], mono: mono && available, available,
      sensitive: id === 'imei',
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
  const commit = row('commit', software.commit && short(software.commit), true);
  // Git's own date, without its timestamp and offset.
  const day = commit.available && software.commit_date?.match(/\d{4}-\d{2}-\d{2}/)?.[0];
  const model = row('model', software.model);
  const summary = [{ ...commit, label: t.software, note: day ? `(${day})` : undefined }, model, uptime];
  const groups: DeviceInfoGroup[] = [
    { id: 'identity', title: t.identity, rows: [
      row('imei', identity.imei, true), row('dongle_id', identity.dongle_id, true),
      row('hardware_serial', identity.hardware_serial, true), row('position', identity.position),
    ] },
    { id: 'software', title: t.software, rows: [
      row('branch', software.branch, true), commit,
      row('last_update', lastUpdate),
    ] },
    { id: 'connectivity', title: t.connectivity, rows: [
      row('sim_state', connectivity.sim_state, true), row('ipv4', connectivity.ipv4, true),
    ] },
    { id: 'runtime', title: t.runtime, rows: [
      row('state', t[runtime.state]), row('boot_time', bootTime),
      row('memory_usage_percent', metric(runtime.memory_usage_percent, '%')),
      row('free_space_percent', metric(runtime.free_space_percent, '%')),
      row('cpu_temp_c', metric(runtime.cpu_temp_c, ' °C')),
      row('carrier', connectivity.carrier), row('technology', connectivity.technology),
      row('modem_version', connectivity.modem_version, true),
    ] },
  ];
  return { summary, groups };
}

/** Before the first reading. Also shown while the page still looks for the server. */
export function StatusSkeleton(props: { locale: Locale }) {
  const t = () => labels[props.locale];
  return <DeviceStatusSkeleton loading={t().loading} labels={[t().software, t().model, t().uptime_seconds]} />;
}

export function SystemStatus(props: {
  locale: Locale; source: ReturnType<typeof createSystemSource>;
  infoOpen: boolean; showInfo: () => void; closeInfo: () => void; copied: (message: string) => void;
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
        <Show when={props.infoOpen} fallback={<StatusSkeleton locale={props.locale} />}><LoadingRows label={t().loading} /></Show>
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
          <DeviceInfoDialog open backBehavior="route" groups={data().groups} labels={t()} onClose={props.closeInfo}
            onCopied={props.copied} />
        </Show>
      </>
    }</Show>
  );
}

/** The same details over another page. Back closes the dialog and keeps that page. */
export function SystemInfoDialog(props: { locale: Locale; source: ReturnType<typeof createSystemSource>; close: () => void }) {
  const t = () => labels[props.locale];
  const groups = createMemo(() => {
    const data = props.source.result();
    return typeof data === 'object' ? describe(data, props.locale).groups : undefined;
  });
  const state = () => {
    const result = props.source.result();
    return result === 'loading' || result === 'unsupported' ? result : 'error';
  };
  return (
    <Show when={groups()} fallback={
      <Dialog open title={t().title} closeLabel={t().close} onClose={props.close}><p role="status">{t()[state()]}</p></Dialog>
    }>{data => <DeviceInfoDialog open groups={data()} labels={t()} onClose={props.close} />}</Show>
  );
}
