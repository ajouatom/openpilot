import { For, Show, createMemo, createSignal } from 'solid-js';
import { Button, Switch } from '@carrot/ui';
import type { RemoteDevice, SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../ConfirmDialog';
import { labels as menus } from '../menus';
import { labels } from '../obd/labels';
import { editableSetting, type SaveSetting } from '../settings/edits';
import { copy } from '../settings/labels';
import type { Bluetooth } from './session';
import type { Labels } from './labels';

// The device connects to the chosen dongle only while this setting is on.
const collecting = 'ObdBleDongle';

type Row = Pick<RemoteDevice, 'address' | 'name'> & Partial<Pick<RemoteDevice, 'paired' | 'connected'>>;

/** Common dongle names. They get their own panel instead of a second row among the remotes. */
export const looksLikeDongle = (name: string) => /obd|elm.?327|vgate|i?car.?pro|v.?linker|konnwei|carista/i.test(name);

export function Dongle(props: {
  locale: Locale; bt: Bluetooth; t: Labels; disabled: boolean; scanned: boolean; pair: (address: string) => void;
  snapshot?: SettingsSnapshot; save: SaveSetting;
}) {
  const [remove, setRemove] = createSignal<Row>();
  const current = () => props.bt.status()?.obd_address ?? '';
  const rows = createMemo(() => {
    const status = props.bt.status();
    // The device cannot tell a dongle from another accessory. Leave out boards and configured remotes.
    const devices: Row[] = (status?.devices ?? []).filter(device => device.address === current()
      || (!device.b1 && !device.config?.enabled && device.address !== status?.b1?.address && device.address !== status?.b1?.selected
        && (props.scanned || (device.paired && looksLikeDongle(device.name)))));
    const selected = devices.find(device => device.address === current());
    const others = devices.filter(device => device !== selected)
      .sort((a, b) => Number(looksLikeDongle(b.name)) - Number(looksLikeDongle(a.name)));
    // A saved dongle can be out of range or the radio may be off.
    return current() ? [selected ?? { address: current(), name: '' }, ...others] : others;
  });
  const [problem, setProblem] = createSignal<Exclude<Awaited<ReturnType<SaveSetting>>, 'saved' | 'replaced'>>();
  const on = () => props.snapshot?.values[collecting] === 1;
  const setting = () => props.snapshot && editableSetting(props.snapshot, collecting);
  async function collect(enabled: boolean) {
    setProblem(undefined);
    if (enabled === on()) return;
    const version = setting()?.version;
    const result = version ? await props.save(collecting, enabled ? 1 : 0, version) : 'failed';
    setProblem(result === 'saved' || result === 'replaced' ? undefined : result);
  }
  // Choosing a dongle also starts collecting. Leaving it keeps the setting, as the installed page does.
  async function select(address: string) {
    const after = await props.bt.request({ action: 'dongle', previous: current(), address });
    if (address && after?.obd_address === address) await collect(true);
  }
  function forget() {
    const row = remove();
    setRemove(undefined);
    if (!row) return;
    if (row.paired) void props.bt.request({ action: 'forget', address: row.address });
    else if (row.address === current()) void select('');
  }
  return (
    <section class="bt-stack bt-panel" data-bt="dongle" aria-labelledby="bt-dongle">
      <div class="bt-actions bt-scan">
        <h2 class="cw-section-title" id="bt-dongle">{labels[props.locale].dongle}</h2>
        <a class="cw-btn cw-btn--secondary cw-btn--sm" href="/system/diagnostics/obd">{menus[props.locale].obd}</a>
      </div>
      <p class="cw-supporting-text">{props.t.dongleHint}</p>
      <Show when={setting()}>
        <div class="bt-toggle" data-bt="collecting">
          <span class="cw-section-label">{props.t.dongleCollect}</span>
          <Switch label={props.t.dongleCollect} checked={on()} onChange={enabled => void collect(enabled)} />
        </div>
        <Show when={current() && !on()}><p role="status">{props.t.dongleIdle}</p></Show>
      </Show>
      <Show when={problem()}>{key => <p role="alert">{props.t.dongleCollect} · {copy[props.locale][key()]}</p>}</Show>
      <For each={rows()} keyed={row => row.address}>{device => {
        const address = device().address;
        const name = () => device().name || address;
        const active = () => address === current();
        const paired = () => !!device().paired && looksLikeDongle(device().name);
        const label = () => active() ? props.t.dongleOff : props.t.dongleUse;
        return (
          <div class="bt-device bt-actions bt-scan" data-dongle={active() ? 'selected' : 'found'} data-address={address}>
            <span class="cw-section-label">{name()}</span>
            <Show when={active() && device().connected !== undefined}>
              <span role="status" class="cw-supporting-text">{device().connected ? props.t.bluetoothConnected : props.t.bluetoothDisconnected}</span>
            </Show>
            <div class="bt-actions">
              <Button size="sm" variant="secondary" class="bt-dongle-use" disabled={props.disabled} aria-label={label() + ' · ' + name()}
                onClick={() => void select(active() ? '' : address)}>{label()}</Button>
              <Show when={active() && device().paired === false && !device().connected && !/ble/i.test(name())}>
                <Button size="sm" variant="secondary" class="bt-pair" disabled={props.disabled} aria-haspopup="dialog"
                  aria-label={props.t.donglePin + ' · ' + name()} onClick={() => props.pair(address)}>{props.t.donglePin}</Button>
              </Show>
              <Show when={active() || paired()}>
                <Button size="sm" class="bt-dongle-remove" variant="weak" disabled={props.disabled} aria-haspopup="dialog"
                  aria-label={props.t.remove + ' · ' + name()} onClick={() => setRemove(device())}>{props.t.remove}</Button>
              </Show>
            </div>
          </div>
        );
      }}</For>
      <ConfirmDialog class="bt-confirm-dongle" open={!!remove()} title={props.t.remove} body={props.t.dongleRemove}
        confirmLabel={props.t.remove} cancelLabel={props.t.cancel} closeLabel={props.t.close}
        disabled={props.disabled} onConfirm={forget} onClose={() => setRemove(undefined)} />
    </section>
  );
}
