import { createEffect, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, IconCheck, IconNavigation, SearchField, Spinner } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
import type { Locale } from '@/shared/lib/shell-copy';
import { mapboxHref } from '../menus';
import { DestinationMap } from './DestinationMap';
import { directDistance, labels } from './labels';
import { createPicker, samePlace } from './picker';
import '../../features/select-destination/destination-picker.css';
import './styles.css';

interface ViewProps {
  locale: Locale;
  /** Opened from the map fee link. Starts at that note instead of the search box. */
  billing?: boolean;
  /** Carrot Navi is guiding now, so a chosen place has to wait. */
  external?: boolean;
  /** Set by the drive popup, which closes once the device has the destination. */
  onSaved?: () => void;
}

function Picker(props: ViewProps & { features: Capabilities }) {
  const t = () => labels[props.locale];
  const picker = createPicker(props.features, () => props.onSaved?.());
  const { state, pending, query, status, results, change, saving } = picker;
  function feedbackLabel() {
    const current = change();
    return current ? t()[current] : '';
  }
  const needsKey = () => !state()?.key_configured || status() === 'missing';
  const cancelLabel = () => state()?.invalid_destination ? t().remove : state()?.destination ? t().cancel : t().clearStops;
  const confirmation = () => state()?.invalid_destination ? t().clearAll : t().confirm;
  const distance = (meters?: number | null) => directDistance(props.locale, meters);
  let costs: HTMLElement | undefined;
  let form: HTMLFormElement | undefined;
  let input: HTMLInputElement | undefined;
  let feedback: HTMLParagraphElement | undefined;
  let heading: HTMLHeadingElement | undefined;
  let warning: HTMLDivElement | undefined;
  let previous: HTMLElement | undefined;
  let entered = false;

  createEffect(state, data => {
    if (!data || entered) return;
    entered = true;
    // The popup opened before its content was ready. Finish the initial focus,
    // but never raise a phone keyboard or move focus the user already placed.
    const dialog = props.onSaved && costs?.closest('dialog');
    if (dialog && document.activeElement === dialog.querySelector('.cw-dialog__head .cw-icon-btn')) {
      if (props.billing) costs?.focus({ preventScroll: true });
      else if (!matchMedia('(pointer: coarse)').matches) input?.focus({ preventScroll: true });
    }
  });
  createEffect(status, value => {
    if (!form?.contains(document.activeElement)) return;
    if (value === 'invalid') input?.focus();
    if (value === 'ok') {
      heading?.focus({ preventScroll: true });
      heading?.closest('section')?.scrollIntoView({ block: 'nearest' });
    }
  });
  createEffect(pending, choice => {
    if (choice === undefined) return;
    if (document.activeElement instanceof HTMLElement) previous = document.activeElement;
    warning?.focus();
  });
  createEffect(change, value => {
    if (!value || document.activeElement !== document.body) return;
    // The cancel button is gone. The next step is a new search.
    if (input && (value === 'cancelled' || value === 'clearedStops')) input.focus();
    else feedback?.focus();
  });

  function problem() {
    const result = status();
    return !result || result === 'ok' || result === 'invalid' || result === 'missing' ? '' : t()[result];
  }

  return (
    <div class="destination-picker">
      <details class="destination-costs cw-supporting-text" open={props.billing}>
        <summary ref={costs} data-autofocus={props.billing ? 'true' : undefined}>{t().costs}</summary>
        <p>{t().info}</p>
      </details>
      <Show when={state()} fallback={
        <Show when={picker.loadError()} fallback={<LoadingRows label={t().loading} />}>
          <div class="app-prefs-group__actions">
            <p role="alert">{t().loadError}</p>
            <Button size="sm" onClick={() => void picker.load()}>{t().retry}</Button>
          </div>
        </Show>
      }>{data =>
        <div class="destination-layout">
          <Show when={!needsKey()} fallback={
            <div class="destination-setup">
              <p role="status">{t().missing}</p>
              <a href={mapboxHref}>{t().setup}</a>
            </div>
          }>
            <Show when={picker.canSearch} fallback={<p class="destination-setup" role="status">{t().unavailable}</p>}>
              <form class="destination-search" ref={form} role="search" aria-label={t().search}
                onSubmit={event => {
                  event.preventDefault();
                  void picker.submit();
                }}>
                <SearchField value={query()} onInput={picker.edit} inputRef={node => { input = node; }}
                  placeholder={t().hint} ariaLabel={t().search} clearLabel={t().clear} />
                <Button type="submit" variant="primary" disabled={saving() || status() === 'searching'}>
                  {t().submit}
                </Button>
                <Show when={status() === 'invalid'}>
                  <span role="alert" class="cw-supporting-text">{t().invalid}</span>
                </Show>
              </form>
            </Show>
          </Show>
          <div class="destination-current">
            <Show when={props.external}>
              <strong>{t().external}</strong>
              <span class="cw-supporting-text">{t().priority}</span>
            </Show>
            <Show when={data().destination || data().has_waypoints || data().invalid_destination}>
              <div class="destination-selection">
                <div>
                  <span class="cw-supporting-text">{data().invalid_destination ? t().corrupt
                    : !data().destination ? t().waypoints : props.external ? t().queued : t().current}</span>
                  <Show when={data().destination}>{place =>
                    <strong class="cw-section-title">{place().place_name}</strong>
                  }</Show>
                  <Show when={distance(data().distance_m)}>{text => <span class="cw-supporting-text">{text()}</span>}</Show>
                </div>
                <Show when={picker.canSave}>
                  <Button class="destination-cancel" size="sm" disabled={saving()}
                    onClick={() => void picker.choose(null)}>{cancelLabel()}</Button>
                </Show>
              </div>
            </Show>
            <Show when={pending() !== undefined}>
              <div class="app-prefs-group destination-pending" ref={warning} tabindex="-1" role="group" aria-label={confirmation()}>
                <strong class="cw-section-label">{pending()?.place_name ?? cancelLabel()}</strong>
                <p>{confirmation()}</p>
                <div class="app-prefs-group__actions">
                  <Button size="sm" onClick={() => { picker.dismiss(); previous?.focus(); }}>{t().keep}</Button>
                  <Button class="destination-confirm" size="sm" variant="danger"
                    onClick={picker.confirm}>{t().proceed}</Button>
                </div>
              </div>
            </Show>
            <p class="destination-feedback" ref={feedback} tabindex="-1" role="status">
              <Show when={saving()}><Spinner size="sm" /> </Show>
              {feedbackLabel()}
            </p>
            <span class="cw-supporting-text">{picker.canSave ? t().session : t().readOnly}</span>
          </div>
          <Show when={!needsKey() && supportsFeature(props.features, 'navigation_preview')}>
            <DestinationMap locale={props.locale} />
          </Show>
          <section class="destination-results" aria-label={t().resultList}>
            <div role="status">
              <Show when={status() === 'ok'}>
                <h2 class="cw-section-label" ref={heading} tabindex="-1">
                  {t().results.replace('{count}', String(results().length))}
                </h2>
                <Show when={!results().length}><p>{t().empty}</p></Show>
              </Show>
              <Show when={problem()}>{text => <p>{text()}</p>}</Show>
            </div>
            <Show when={status() === 'rejected'}>
              <div class="destination-setup"><a href={mapboxHref}>{t().setup}</a></div>
            </Show>
            <For each={results()}>{place => {
              const current = () => samePlace(data().destination, place);
              return (
                <button class="destination-result" type="button" aria-current={current() ? 'true' : undefined}
                  title={t().choose.replace('{name}', place.name)} disabled={!picker.canSave || saving()}
                  onClick={() => void picker.choose(place)}>
                  <Show when={current()} fallback={<IconNavigation class="cw-icon cw-icon--sm" />}>
                    <IconCheck class="cw-icon cw-icon--sm" />
                  </Show>
                  <span>
                    <strong class="cw-section-label">{place.name}</strong>
                    <Show when={place.address}><span class="cw-supporting-text">{place.address}</span></Show>
                  </span>
                  <Show when={distance(place.distance_m)}>{text => <span class="cw-supporting-text">{text()}</span>}</Show>
                </button>
              );
            }}</For>
          </section>
        </div>
      }</Show>
    </div>
  );
}

export function DestinationView(props: ViewProps & { features?: Capabilities }) {
  return (
    <Show keyed when={supportsFeature(props.features, 'read_destination') && props.features}
      fallback={<Show when={props.features}><p role="status">{labels[props.locale].unsupported}</p></Show>}>
      {features => <Picker {...props} features={features} />}
    </Show>
  );
}
