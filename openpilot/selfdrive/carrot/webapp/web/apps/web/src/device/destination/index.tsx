import { createEffect, For, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, IconCheck, IconNavigation, SearchField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { mapboxHref } from '../menus';
import { DestinationMap } from './DestinationMap';
import { labels } from './labels';
import { createPicker, samePlace } from './picker';
import './styles.css';

function Picker(props: { locale: Locale; features: Capabilities }) {
  const t = () => labels[props.locale];
  const picker = createPicker(props.features);
  const { state, pending, query, status, results, change, saving } = picker;
  function feedbackLabel() {
    const current = change();
    return current ? t()[current] : '';
  }
  const needsKey = () => !state()?.key_configured || status() === 'missing';
  const cancelLabel = () => state()?.invalid_destination ? t().remove : state()?.destination ? t().cancel : t().clearStops;
  const confirmation = () => state()?.invalid_destination ? t().clearAll : t().confirm;
  let form: HTMLFormElement | undefined;
  let input: HTMLInputElement | undefined;
  let feedback: HTMLParagraphElement | undefined;
  let heading: HTMLHeadingElement | undefined;
  let warning: HTMLDivElement | undefined;
  let previous: HTMLElement | undefined;

  createEffect(status, value => {
    if (!form?.contains(document.activeElement)) return;
    if (value === 'invalid') input?.focus();
    if (value === 'ok') heading?.focus();
  });
  createEffect(pending, choice => {
    if (choice === undefined) return;
    if (document.activeElement instanceof HTMLElement) previous = document.activeElement;
    warning?.focus();
  });
  createEffect(change, value => {
    if (value && document.activeElement === document.body) feedback?.focus();
  });

  function resultLabel() {
    const result = status();
    if (!result || result === 'missing') return '';
    if (result !== 'ok') return t()[result];
    return results().length ? t().results.replace('{count}', String(results().length)) : t().empty;
  }

  return (
    <div class="destination-picker">
      <p class="destination-feedback" ref={feedback} tabindex="-1" role="status">
        <Show when={saving()}><Spinner size="sm" /> </Show>
        {feedbackLabel()}
      </p>
      <Show when={state()} fallback={
        <Show when={picker.loadError()} fallback={<p role="status"><Spinner size="sm" /> {t().loading}</p>}>
          <div class="app-prefs-group__actions">
            <p role="alert">{t().loadError}</p>
            <Button size="sm" onClick={() => void picker.load()}>{t().retry}</Button>
          </div>
        </Show>
      }>{data =>
        <div class="destination-layout">
          <div class="destination-controls">
            <Show when={picker.canSearch && !needsKey()}>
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
              </form>
            </Show>
            <Show when={needsKey() || status() === 'rejected'}>
              <div class="destination-setup">
                <Show when={needsKey()}><p role="status">{t().missing}</p></Show>
                <a href={mapboxHref}>{t().setup}</a>
              </div>
            </Show>
            <Show when={!picker.canSearch && !needsKey()}><p role="status">{t().unavailable}</p></Show>
            <div class="destination-current">
              <Show when={data().destination || data().has_waypoints || data().invalid_destination}>
                <div class="destination-selection">
                  <div>
                    <span class="cw-supporting-text">{data().invalid_destination ? t().corrupt : data().destination ? t().current : t().waypoints}</span>
                    <Show when={data().destination}>{place =>
                      <strong class="cw-section-label">{place().place_name}</strong>
                    }</Show>
                  </div>
                  <Show when={picker.canSave}>
                    <Button class="destination-cancel" size="sm" disabled={saving()}
                      onClick={() => void picker.choose(null)}>{cancelLabel()}</Button>
                  </Show>
                </div>
              </Show>
              <span class="cw-supporting-text">{picker.canSave ? t().session : t().readOnly}</span>
            </div>
            <Show when={pending() !== undefined}>
              <div class="app-prefs-group" ref={warning} tabindex="-1" role="group" aria-label={confirmation()}>
                <strong class="cw-section-label">{pending()?.place_name ?? cancelLabel()}</strong>
                <p>{confirmation()}</p>
                <div class="app-prefs-group__actions">
                  <Button size="sm" onClick={() => { picker.dismiss(); previous?.focus(); }}>{t().keep}</Button>
                  <Button class="destination-confirm" size="sm" variant="danger"
                    onClick={picker.confirm}>{t().proceed}</Button>
                </div>
              </div>
            </Show>
            <div class="destination-results">
              <div role="status">
                <h2 class="cw-section-label" ref={heading} tabindex="-1">{resultLabel()}</h2>
              </div>
              <Show when={results().length > 0}>
                <ul class="app-sheet-list app-sheet-list--compact" aria-label={resultLabel()}>
                  <For each={results()}>{place => {
                    const current = () => samePlace(data().destination, place);
                    return (
                      <li>
                        <button class="destination-result app-sheet-option" type="button"
                          aria-current={current() ? 'true' : undefined} disabled={!picker.canSave || saving()}
                          onClick={() => void picker.choose(place)}>
                          <Show when={current()} fallback={<IconNavigation class="cw-icon cw-icon--sm" />}>
                            <IconCheck class="cw-icon cw-icon--sm" />
                          </Show>
                          <span class="app-sheet-option__title">{place.place_name}</span>
                        </button>
                      </li>
                    );
                  }}</For>
                </ul>
              </Show>
            </div>
            <details class="destination-costs cw-supporting-text">
              <summary>{t().costs}</summary>
              <p>{t().info}</p>
            </details>
          </div>
          <Show when={supportsFeature(props.features, 'navigation_preview')}>
            <DestinationMap locale={props.locale} />
          </Show>
        </div>
      }</Show>
    </div>
  );
}

export function DestinationView(props: { locale: Locale; features?: Capabilities }) {
  return (
    <Show keyed when={supportsFeature(props.features, 'read_destination') && props.features}
      fallback={<Show when={props.features}><p role="status">{labels[props.locale].unsupported}</p></Show>}>
      {features => <Picker locale={props.locale} features={features} />}
    </Show>
  );
}
