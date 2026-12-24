import { createEffect, createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import type { Capabilities, VehicleOption } from '@carrot/protocol';
import type { createVehicleSource } from '@carrot/device-entry';
import { Button, Dialog, IconCheck, SearchField, Toast } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { createVehicleIndex, normalize } from '@/shared/lib/vehicle-search';
import { createReboot } from '../power';
import { labels } from './labels';
import './vehicle.css';

type Choice = { vehicle: VehicleOption; version: string };

type Props = {
  locale: Locale; features: Capabilities | undefined; source: ReturnType<typeof createVehicleSource>; close: () => void;
};

/** The result outlives the dialog, so its toast stays with the page behind it. */
export function VehiclePicker(props: Props & { open: boolean }) {
  const toast = createToast();
  return <>
    <Show when={props.open}>
      <VehicleDialog locale={props.locale} features={props.features} source={props.source} close={props.close} notify={toast.show} />
    </Show>
    <Toast message={toast.message()} />
  </>;
}

function VehicleDialog(props: Props & { notify: (message: string) => void }) {
  const t = () => labels[props.locale];
  const source = props.source;
  const reboot = createReboot(props);
  const [query, search] = createSignal('');
  const [maker, choose] = createSignal('');
  const [preview, select] = createSignal<Choice>();
  const [rebooting, setRebooting] = createSignal(false);
  const data = () => source.status() === 'ready' ? source.snapshot() : undefined;
  const index = createMemo(() => createVehicleIndex(data()?.vehicles ?? []));
  const term = createMemo(() => normalize(query()));
  const browsing = () => !maker() && !term();
  // A selection missing from the list is still the saved one.
  const saved = createMemo((): VehicleOption | undefined => {
    const name = data()?.selected;
    return name ? data()!.vehicles.find(vehicle => vehicle.name === name) ?? { name, platform: null } : undefined;
  });
  const matches = createMemo(() => {
    const current = saved();
    return browsing() ? current ? [current] : [] : index().searchVehicles(maker(), term());
  });
  const feedback = () => {
    const result = source.result();
    return source.busy() ? t().saving : result ? t()[result] : '';
  };
  const description = createUniqueId();
  let body: HTMLParagraphElement | undefined;

  // The steps replace each other in one dialog. Land on the safe button while
  // confirming, and return to the search when the list is replaced.
  function refocus(list = 'input[type="search"]') {
    requestAnimationFrame(() => {
      const dialog = body?.closest('dialog');
      if (!dialog?.open) return;
      dialog.querySelector<HTMLElement>(preview() ? '.cw-dialog__foot button:enabled' : list)?.focus({ preventScroll: true });
    });
  }
  function browse(name = '') {
    choose(name);
    search('');
    refocus();
  }
  function back() {
    select(undefined);
    refocus();
  }
  async function apply() {
    const choice = preview();
    if (!choice) return;
    // The saved vehicle needs no second write. Only its restart can still be open.
    const unchanged = choice.vehicle.name === data()?.selected;
    if (!unchanged) await source.save(choice.vehicle.name, choice.version);
    if (preview() !== choice) return;
    if (!unchanged && source.result() !== 'saved') return back();
    if (source.snapshot()?.restart_required && reboot.supported()) {
      setRebooting(true);
      reboot.ask();
      refocus();
    } else {
      props.notify(source.snapshot()?.restart_required ? t().dvPending : t().saved);
      props.close();
    }
  }
  function close() {
    if (rebooting() && !reboot.settled()) props.notify(t().dvPending);
    props.close();
  }
  createEffect(() => reboot.state() === 'requested', requested => {
    if (!requested) return;
    props.notify(t().restarting);
    props.close();
  });
  createEffect(() => Boolean(data()), ready => {
    // Opened by its address, the list arrives after the dialog chose its first control.
    if (ready && !preview() && document.activeElement?.closest('.cw-dialog__head'))
      refocus(matchMedia('(pointer: coarse)').matches ? '.app-sheet-option:enabled' : undefined);
  });

  return (
    <Dialog open backBehavior="route" class="vehicle-picker" title={rebooting() ? t().reboot : t().title}
      closeLabel={t().close} describedBy={preview() ? description : undefined} onClose={close}
      footer={<Show when={preview()}>
        <Show when={rebooting()} fallback={<>
          <Button variant="secondary" disabled={source.busy()} onClick={back}>{t().cancel}</Button>
          <Button variant="primary" disabled={source.busy() || preview()?.version !== data()?.version}
            onClick={() => void apply()}>{t().apply}</Button>
        </>}>
          <Button variant="secondary" onClick={close}>{reboot.settled() ? t().close : t().later}</Button>
          <Show when={!reboot.settled()}>
            <Button variant="primary" disabled={!reboot.ready()} onClick={() => {
              reboot.confirm();
              refocus();
            }}>{t().reboot}</Button>
          </Show>
        </Show>
      </Show>}>
      <Show when={source.status() === 'loading'}><LoadingRows label={t().loading} /></Show>
      <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().error}</p>
          <Button size="sm" variant="secondary" onClick={source.retry}>{t().retry}</Button>
        </div>
      </Show>
      <p ref={body} class={feedback() && !rebooting() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
      <Show when={data()}>{data =>
        <Show when={preview()} fallback={<>
          <Show when={!data().version}><p class="cw-supporting-text">{t().readOnly}</p></Show>
          <Show when={maker()}>
            <Button variant="ghost" onClick={() => browse()}>{t().makers} · {maker()}</Button>
          </Show>
          <SearchField autofocus={!matchMedia('(pointer: coarse)').matches} value={query()} onInput={search}
            placeholder={t().search} ariaLabel={t().search} clearLabel={t().clear} />
          <Show when={matches().length || (browsing() && index().makers.length)}
            fallback={<p class="app-sheet-empty" role="status">{t().empty}</p>}>
            <ul class="app-sheet-list">
              <For each={matches()}>{vehicle => {
                const current = () => vehicle.name === data().selected;
                const disabled = () => !data().version || (!vehicle.platform && !current()) || source.busy();
                return (
                  <li>
                    <button type="button" class="app-sheet-option" aria-pressed={current() ? 'true' : 'false'}
                      disabled={disabled()} onClick={() => {
                        const version = data().version;
                        if (!version || disabled()) return;
                        select({ vehicle, version });
                        refocus();
                      }}>
                      <span class="app-sheet-option__copy">
                        <span class="app-sheet-option__title">{vehicle.name}</span>
                        <Show when={current()}><span class="app-sheet-option__meta">{t().selected}</span></Show>
                        <Show when={!vehicle.platform && !current()}><span class="app-sheet-option__meta">{t().unmapped}</span></Show>
                      </span>
                      <Show when={current()}><IconCheck class="cw-icon cw-icon--sm" /></Show>
                    </button>
                  </li>
                );
              }}</For>
              <Show when={browsing()}>
                <For each={index().makers}>{({ name, count }) =>
                  <li>
                    <button type="button" class="app-sheet-option" onClick={() => browse(name)}>
                      <span class="app-sheet-option__title">{name}</span>
                      <span class="app-sheet-option__meta">{count}</span>
                    </button>
                  </li>
                }</For>
              </Show>
            </ul>
          </Show>
        </>}>{choice => <>
          <strong>{choice().vehicle.name}</strong>
          <p class="cw-supporting-text">{choice().vehicle.platform}</p>
          <Show when={rebooting()} fallback={
            <p id={description}>{data().selected ? t().replace(data().selected!) : t().confirm}</p>
          }>
            <Show when={!reboot.settled()}><p id={description}>{t().rebootPrompt}</p></Show>
            <reboot.Status />
          </Show>
        </>}</Show>
      }</Show>
    </Dialog>
  );
}
