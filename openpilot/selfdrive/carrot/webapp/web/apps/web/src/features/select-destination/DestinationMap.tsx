import { For } from 'solid-js';
import { DestinationPlan, activeDestination, destinationName, destinations, type Destination } from '@/entities/destinations';
import { t } from '@/shared/i18n';

export function DestinationMap(props: { onChoose: (place: Destination) => void }) {
  return (
    <div class="destination-map" role="group" aria-label={t('destinationPreview')}>
      <DestinationPlan place={activeDestination()} />
      <span class="destination-map__here" role="img" aria-label={t('destinationHere')} title={t('destinationHere')} />
      <For each={destinations}>{(place) =>
        <button type="button" class="destination-pin" data-place={place.id}
          style={{ left: place.point[0] / 640 * 100 + '%', top: place.point[1] / 420 * 100 + '%' }}
          aria-label={t('destinationChoose', { name: destinationName(place) })}
          aria-current={activeDestination()?.id === place.id ? 'location' : undefined}
          data-active={activeDestination()?.id === place.id ? 'true' : undefined}
          onClick={() => props.onChoose(place)}>
          <span>{destinationName(place)}</span>
        </button>
      }</For>
    </div>
  );
}
