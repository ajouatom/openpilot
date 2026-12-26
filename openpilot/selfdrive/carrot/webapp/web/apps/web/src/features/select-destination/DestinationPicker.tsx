import { For, Show, createMemo, createSignal } from 'solid-js';
import { Button, IconCheck, IconNavigation, SearchField } from '@carrot/ui';
import {
  activeDestination, clearDestination, currentDestination, destinationName, destinations,
  externalNavigation, mapboxConfigured, searchDestinations, setCurrentDestination, type Destination,
} from '@/entities/destinations';
import { formatNumber, locale, t } from '@/shared/i18n';
import { DestinationMap } from './DestinationMap';
import './destination-picker.css';

function trip(place: Destination) {
  return t('destinationTrip', { distance: formatNumber(place.distanceKm), minutes: formatNumber(place.etaMin) });
}

export function DestinationPicker(props: { billing: boolean; onChoose?: () => void }) {
  const [query, setQuery] = createSignal('');
  const [submitted, setSubmitted] = createSignal<string | null>(null);
  const [cancelled, setCancelled] = createSignal(false);
  let input: HTMLInputElement | undefined;
  let resultsTitle: HTMLHeadingElement | undefined;
  const invalid = createMemo(() => {
    const term = submitted();
    if (term === null) return false;
    const length = Array.from(term).length;
    return length < 2 || length > 200;
  });
  const matches = createMemo(() => {
    const term = submitted();
    return term === null ? destinations : invalid() ? [] : searchDestinations(term);
  });

  function choose(place: Destination) {
    if (!mapboxConfigured()) return;
    setCancelled(false);
    setCurrentDestination(place);
    props.onChoose?.();
  }

  function cancel() {
    clearDestination();
    setCancelled(true);
    input?.focus();
  }

  return (
    <div class="destination-picker">
      <details class="destination-costs cw-supporting-text" open={props.billing}>
        <summary data-autofocus={props.billing ? 'true' : undefined}>{t('destinationCosts')}</summary>
        <p>{t('destinationInfo')}</p>
      </details>
      <div class="destination-layout">
        <Show when={mapboxConfigured()} fallback={
          <div class="destination-setup">
            <p>{t('destinationNoKey')}</p>
            <a href="#/system/diagnostics?focus=mapbox-token">{t('destinationKey')}</a>
          </div>
        }>
          <form class="destination-search" role="search" aria-label={t('destinationSearch')}
            onSubmit={(event) => {
              event.preventDefault();
              setCancelled(false);
              setSubmitted(query().trim());
              requestAnimationFrame(() => {
                if (submitted() === null) return;
                if (invalid()) {
                  input?.focus();
                  return;
                }
                resultsTitle?.focus({ preventScroll: true });
                resultsTitle?.closest('section')?.scrollIntoView({ block: 'nearest' });
              });
            }}>
            <SearchField autofocus={!props.billing && !matchMedia('(pointer: coarse)').matches}
              value={query()} ariaLabel={t('destinationSearch')} placeholder={t('destinationHint')}
              clearLabel={t('destinationClear')} inputRef={(node) => { input = node; }}
              onInput={(value) => { setQuery(value); setSubmitted(null); setCancelled(false); }} />
            <Button type="submit" variant="primary">{t('destinationSubmit')}</Button>
            <Show when={invalid()}>
              <span role="alert" class="cw-supporting-text">{t('destinationValidation')}</span>
            </Show>
          </form>
        </Show>
        <div class="destination-current" role="status" aria-atomic="true">
          <Show when={externalNavigation()}>
            <strong>{t('destinationExternal')} · {destinationName(activeDestination()!)}</strong>
            <span class="cw-supporting-text">{t('destinationPriority')}</span>
          </Show>
          <Show when={currentDestination()}>{(place) =>
            <div class="destination-selection">
              <div>
                <span class="cw-supporting-text">{t(externalNavigation() ? 'destinationSaved' : 'destinationCurrent')}</span>
                <strong class="cw-section-title">{destinationName(place())}</strong>
                <span class="cw-supporting-text">{trip(place())}</span>
              </div>
              <Button size="sm" onClick={cancel}>{t('destinationCancel')}</Button>
            </div>
          }</Show>
          <Show when={cancelled()}><span>{t('destinationCancelled')}</span></Show>
          <span class="cw-supporting-text">{t('destinationSession')}</span>
        </div>
        <Show when={mapboxConfigured()}>
          <DestinationMap onChoose={choose} />
          <section class="destination-results" hidden={invalid()} aria-labelledby="destination-results-title">
            <div role="status">
              <h2 ref={(node) => { resultsTitle = node; }} tabindex={-1} class="cw-section-label" id="destination-results-title">
                {submitted() === null ? t('destinationExamples') : t('destinationResults', { count: matches().length })}
              </h2>
              <Show when={!matches().length}>
                <p>{t('destinationEmpty')}</p>
              </Show>
            </div>
            <For each={matches()}>{(place) =>
              <button class="destination-result" type="button" onClick={() => choose(place)}
                aria-current={currentDestination()?.id === place.id ? 'true' : undefined}
                title={t('destinationChoose', { name: destinationName(place) })}>
                <Show when={currentDestination()?.id === place.id} fallback={<IconNavigation class="cw-icon cw-icon--sm" />}>
                  <IconCheck class="cw-icon cw-icon--sm" />
                </Show>
                <span>
                  <strong class="cw-section-label">{destinationName(place)}</strong>
                  <span class="cw-supporting-text">{place.address[locale()]}</span>
                </span>
                <span class="cw-supporting-text">{trip(place)}</span>
              </button>
            }</For>
          </section>
        </Show>
      </div>
    </div>
  );
}
