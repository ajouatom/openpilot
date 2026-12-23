import { createMemo, createSignal, createUniqueId, For, Show } from 'solid-js';
import type { Capabilities, VehicleOption, VehicleSnapshot } from '@carrot/protocol';
import { Button, Dialog, IconCheck, SearchField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createVehicleIndex, normalize } from '@/shared/lib/vehicle-search';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import { VehicleReboot } from '../power';
import { labels } from './labels';
import { createVehicleSource } from '@carrot/device-entry';
import './vehicle.css';

function VehicleCatalog(props: {
  data: VehicleSnapshot; locale: Locale; busy: boolean; save: (name: string, version: string) => Promise<void>;
}) {
  const t = () => labels[props.locale];
  const [query, search] = createSignal('');
  const [maker, choose] = createSignal('');
  const [preview, select] = createSignal<{ vehicle: VehicleOption; version: string }>();
  const index = createMemo(() => createVehicleIndex(props.data.vehicles));
  const term = createMemo(() => normalize(query()));
  const browsing = () => !maker() && !term();
  const matches = createMemo(() => browsing() ? [] : index().searchVehicles(maker(), term()));
  const description = createUniqueId();
  let input: HTMLInputElement;
  function changeMaker(name: string) {
    choose(name);
    search('');
    requestAnimationFrame(() => input.focus());
  }
  const cancel = () => select(undefined);
  return (
    <>
      <Show when={maker()}>
        <div class="app-prefs-group__actions">
          <Button variant="ghost" onClick={() => changeMaker('')}>{t().makers} · {maker()}</Button>
        </div>
      </Show>
      <SearchField value={query()} onInput={search} inputRef={el => { input = el; }}
        placeholder={t().search} ariaLabel={t().search} clearLabel={t().clear} />
      <Show when={browsing() ? index().makers.length : matches().length}
        fallback={<p class="app-sheet-empty" role="status">{t().empty}</p>}>
        <ul class="app-sheet-list" aria-label={browsing() ? t().makers : t().search}>
          <Show when={browsing()}>
            <For each={index().makers}>{({ name, count }) =>
              <li>
                <button type="button" class="app-sheet-option" onClick={() => changeMaker(name)}>
                  <span class="app-sheet-option__title">{name}</span>
                  <span class="app-sheet-option__meta">{count}</span>
                </button>
              </li>
            }</For>
          </Show>
          <For each={matches()}>{vehicle => {
            const current = () => vehicle.name === props.data.selected;
            const disabled = () => !props.data.version || !vehicle.platform || current() || props.busy;
            return (
              <li>
                <button type="button" class="app-sheet-option" aria-haspopup="dialog"
                  aria-pressed={current() ? 'true' : 'false'} disabled={disabled()} onClick={() => {
                    const version = props.data.version;
                    if (version && !disabled()) select({ vehicle, version });
                  }}>
                  <span class="app-sheet-option__copy">
                    <span class="app-sheet-option__title">{vehicle.name}</span>
                    <span class="app-sheet-option__meta">{vehicle.platform || t().unmapped}</span>
                  </span>
                  <Show when={current()}><IconCheck class="cw-icon cw-icon--sm" /></Show>
                </button>
              </li>
            );
          }}</For>
        </ul>
      </Show>
      <Show keyed when={preview()}>{({ vehicle, version }) =>
        <Dialog open title={t().confirm} closeLabel={t().close} describedBy={description} onClose={cancel}
          footer={
            <>
              <Button variant="secondary" onClick={cancel}>{t().cancel}</Button>
              <Button variant="primary" disabled={props.busy || version !== props.data.version} onClick={() => {
                cancel();
                void props.save(vehicle.name, version);
                requestAnimationFrame(() => input.focus());
              }}>{t().save}</Button>
            </>
          }>
          <div id={description}>
            <strong>{vehicle.name}</strong>
            <p class="cw-supporting-text">{vehicle.platform}</p>
            <Show when={vehicle.platform !== props.data.fingerprint}><p>{t().dvPending}</p></Show>
          </div>
        </Dialog>
      }</Show>
    </>
  );
}

export function VehicleView(props: { locale: Locale; features: Capabilities | undefined }) {
  const t = () => labels[props.locale];
  const source = createVehicleSource(() => props.features);
  const feedback = () => {
    const result = source.result();
    return source.busy() ? t().saving : result ? t()[result] : '';
  };
  return (
    <section class="vehicle-panel app-prefs-group" aria-label={t().search}>
      <Show when={source.status() === 'loading'}><p role="status"><Spinner size="sm" /> {t().loading}</p></Show>
      <Show when={source.status() === 'unsupported'}><p role="status">{t().unsupported}</p></Show>
      <Show when={source.status() === 'error'}>
        <div class="app-prefs-group__actions">
          <p role="alert">{t().error}</p>
          <Button size="sm" variant="secondary" onClick={() => source.retry()}>{t().retry}</Button>
        </div>
      </Show>
      <p class={feedback() ? 'cw-supporting-text' : 'cw-visually-hidden'} role="status">{feedback()}</p>
      <Show when={source.status() === 'ready' && source.snapshot()}>{data =>
        <>
          <ul class="system-list preference-list">
            <Row label={t().selected} help={data().restart_required ? t().dvPending : undefined}>
              <span class="system-row__side">{data().selected || t().none}</span>
            </Row>
            <Row label={t().fingerprint}>
              <span class="system-row__side">{data().fingerprint || t().unavailable}</span>
            </Row>
          </ul>
          <Show keyed when={source.result() === 'saved' && data().restart_required && data().version}>
            {_version => <VehicleReboot locale={props.locale} features={props.features} />}
          </Show>
          <Show when={!data().version}><p class="cw-supporting-text">{t().readOnly}</p></Show>
          <VehicleCatalog locale={props.locale} data={data()} busy={source.busy()} save={source.save} />
        </>
      }</Show>
    </section>
  );
}
