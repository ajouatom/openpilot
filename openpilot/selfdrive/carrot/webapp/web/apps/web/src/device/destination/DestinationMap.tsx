import { Show } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';
import { createPreview, type Preview } from './preview';

/** One device frame with the credits its map sources require. */
export function MapFrame(props: { preview: Preview; src: string; locale: Locale }) {
  return (
    <>
      <img class="device-map__image" src={props.src} alt={labels[props.locale].preview}
        onError={event => props.preview.reject(event.currentTarget.src)} />
      <span class="device-map__credits">© Mapbox © OpenStreetMap · Protomaps</span>
    </>
  );
}

export function DestinationMap(props: { locale: Locale }) {
  const preview = createPreview(1000);
  return (
    <div class="destination-map device-map" data-status={preview.url() ? 'ready' : preview.reason()}>
      <Show when={preview.url()}>{src => <MapFrame preview={preview} src={src()} locale={props.locale} />}</Show>
      <span role="status" class="cw-supporting-text">{preview.url() ? '' : labels[props.locale][preview.reason()]}</span>
    </div>
  );
}
