import { createMemo } from 'solid-js';
import { SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels as menus } from '../menus';
import { labels } from '../obd/labels';
import type { Bluetooth } from './session';
import type { Labels } from './labels';

export function Dongle(props: { locale: Locale; bt: Bluetooth; t: Labels; disabled: boolean }) {
  const current = () => props.bt.status()?.obd_address ?? '';
  const title = () => labels[props.locale].dongle;
  const options = createMemo(() => {
    const status = props.bt.status();
    const devices = (status?.devices ?? []).filter(device =>
      !device.b1 && device.address !== status?.b1?.address && device.address !== status?.b1?.selected
    ).map(({ address, name }) => ({
      value: address, label: name && name !== address ? name + ' · ' + address : address,
    }));
    // A saved dongle can be out of range or the radio may be off.
    if (current() && !devices.some(option => option.value === current())) {
      devices.unshift({ value: current(), label: current() });
    }
    return [{ value: '', label: props.t.noDongle }, ...devices];
  });
  const select = (address: string) => {
    if (address !== current()) void props.bt.request({ action: 'dongle', previous: current(), address });
  };
  return (
    <section class="bt-stack bt-panel" data-bt="dongle" aria-labelledby="bt-dongle">
      <div class="bt-actions bt-scan">
        <h2 class="cw-section-title" id="bt-dongle">{title()}</h2>
        <a class="cw-btn cw-btn--secondary cw-btn--sm" href="/system/diagnostics/obd">{menus[props.locale].obd}</a>
      </div>
      <div class="bt-field">
        <SelectField label={title()} options={options()} disabled={props.disabled || options().length < 2}
          value={current()} onChange={select} />
      </div>
    </section>
  );
}
