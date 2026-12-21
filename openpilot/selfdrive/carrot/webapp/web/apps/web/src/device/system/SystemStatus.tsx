import { createMemo, createSignal, Show } from 'solid-js';
import type { Capabilities, SystemSnapshot } from '@carrot/protocol';
import { Button, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DeviceInfoDialog, DeviceStatusBar, type DeviceInfoGroup, type DeviceInfoRow } from '@/shared/ui/device-info';
import { labels } from './labels';
import { createSystemSource } from './source';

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
  const updated = new Date(Number(software.last_update) * 1000);
  const lastUpdate = software.last_update && Number.isFinite(updated.getTime())
    ? updated.toLocaleString(locale, { dateStyle: 'medium', timeStyle: 'short' }) : software.last_update;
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
      uptime, row('state', t[runtime.state]),
      row('memory_usage_percent', metric(runtime.memory_usage_percent, '%')),
      row('free_space_percent', metric(runtime.free_space_percent, '%')),
      row('cpu_temp_c', metric(runtime.cpu_temp_c, ' °C')),
    ] },
  ];
  return { summary, groups };
}

function DeviceStatus(props: { snapshot: SystemSnapshot; locale: Locale }) {
  const [open, setOpen] = createSignal(false);
  const data = createMemo(() => describe(props.snapshot, props.locale));
  return (
    <>
      <DeviceStatusBar title={labels[props.locale].title} rows={data().summary} onOpen={() => setOpen(true)} />
      <Show when={open()}>
        <DeviceInfoDialog open groups={data().groups} labels={labels[props.locale]} onClose={() => setOpen(false)} />
      </Show>
    </>
  );
}

export function SystemStatus(props: { locale: Locale; features: Capabilities | undefined }) {
  const t = () => labels[props.locale];
  const { result, retry } = createSystemSource(() => props.features);
  const snapshot = () => {
    const data = result();
    return typeof data === 'object' ? data : undefined;
  };
  return (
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
      <Show when={snapshot()}>{data => <DeviceStatus snapshot={data()} locale={props.locale} />}</Show>
    </>
  );
}
