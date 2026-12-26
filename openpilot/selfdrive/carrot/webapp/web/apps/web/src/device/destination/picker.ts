import { createSignal, onCleanup, onSettled } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type Destination, type DestinationPlace, type DestinationState,
  type SearchStatus,
} from '@carrot/protocol';

const path = '/api/v1/navigation/destination';
const failures: readonly SearchStatus[] = ['missing', 'rejected', 'rate_limited', 'offline', 'unavailable'];
type Search = SearchStatus | 'invalid' | 'searching';
type Change = 'saving' | 'saved' | 'cancelled' | 'clearedStops' | 'conflict' | 'unknown';

function valid(place: Destination) {
  return typeof place?.place_name === 'string' && !!place.place_name.trim()
    && Number.isFinite(place.latitude) && Math.abs(place.latitude) <= 85.05112878
    && Number.isFinite(place.longitude) && Math.abs(place.longitude) <= 180;
}

const measured = (meters: unknown) => meters === null || (typeof meters === 'number' && Number.isFinite(meters) && meters >= 0);

function listed(place: DestinationPlace) {
  return valid(place) && typeof place.name === 'string' && !!place.name.trim()
    && (place.address === null || typeof place.address === 'string') && measured(place.distance_m);
}

function checked(data: DestinationState) {
  if (typeof data?.revision !== 'string' || !data.revision || typeof data.key_configured !== 'boolean'
    || typeof data.invalid_destination !== 'boolean' || (data.invalid_destination && data.destination !== null)
    || typeof data.has_waypoints !== 'boolean' || (data.destination !== null && !valid(data.destination))
    || !measured(data.distance_m)) {
    throw new HttpError('invalid');
  }
  return data;
}

export function samePlace(current: Destination | null, place: Destination | null) {
  return current?.latitude === place?.latitude && current?.longitude === place?.longitude
    && current?.place_name === place?.place_name;
}

export function createPicker(features: Capabilities, onSaved: () => void) {
  const canSave = supportsFeature(features, 'save_destination');
  const canSearch = supportsFeature(features, 'search_destination');
  const [state, setState] = createSignal<DestinationState>();
  const [loadError, setLoadError] = createSignal(false);
  const [query, setQuery] = createSignal('');
  const [status, setStatus] = createSignal<Search>();
  const [results, setResults] = createSignal<DestinationPlace[]>([]);
  const [change, setChange] = createSignal<Change>();
  const [pending, setPending] = createSignal<Destination | null>();
  const saving = () => change() === 'saving';
  const controller = new AbortController();
  const { signal } = controller;
  let search: AbortController | undefined;

  async function load() {
    setLoadError(false);
    setState(undefined);
    try {
      const data = checked(await apiJson('get', path, { signal }));
      if (!signal.aborted) setState(data);
    } catch {
      if (!signal.aborted) setLoadError(true);
    }
  }
  onSettled(() => { void load(); });
  onCleanup(() => {
    controller.abort();
    search?.abort();
  });

  function reset() {
    search?.abort();
    setStatus(undefined);
    setResults([]);
    setPending(undefined);
  }

  function edit(value: string) {
    reset();
    if (!saving()) setChange(undefined);
    setQuery(value);
  }

  async function submit() {
    if (!canSearch || !state()?.key_configured || saving()) return;
    const term = query().trim();
    reset();
    setChange(undefined);
    const size = Array.from(term).length;
    if (size < 2 || size > 200) return setStatus('invalid');
    search = new AbortController();
    const request = search.signal;
    setStatus('searching');
    try {
      const data = await apiJson('post', '/api/v1/navigation/search', {
        signal: request, timeoutMs: 12000, body: { query: term },
      });
      if (request.aborted) return;
      if (data?.status === 'ok' && Array.isArray(data.results) && data.results.every(listed)) {
        setResults(data.results);
        setStatus('ok');
      } else setStatus(failures.includes(data?.status) ? data.status : 'unavailable');
    } catch {
      if (!request.aborted) setStatus('unavailable');
    }
  }

  async function choose(place: Destination | null, confirmed = false) {
    // A search result has fields for the list only. Save exactly what the device stores.
    const destination = place && { latitude: place.latitude, longitude: place.longitude, place_name: place.place_name };
    const before = state();
    if (!canSave || !before || saving()) return;
    if ((before.has_waypoints || before.invalid_destination) && !confirmed) {
      setPending(destination);
      return;
    }
    reset();
    setChange('saving');
    try {
      const result = checked(await apiJson('patch', path, {
        signal, body: { expected: before.revision, destination },
      }));
      if (signal.aborted) return;
      if (!samePlace(result.destination, destination) || result.has_waypoints || result.invalid_destination) throw new HttpError('invalid');
      setState(result);
      setQuery('');
      setChange(destination ? 'saved' : (before.destination || before.invalid_destination) ? 'cancelled' : 'clearedStops');
      if (destination) onSaved();
    } catch (error) {
      if (signal.aborted) return;
      // Re-read the revision after a conflict or lost reply. Never replay a change.
      setChange(error instanceof HttpError && error.status === 409 ? 'conflict' : 'unknown');
      await load();
    }
  }

  function confirm() {
    const destination = pending();
    if (destination !== undefined) void choose(destination, true);
  }

  return {
    canSave, canSearch, state, load, loadError, query, edit, submit, status, results, saving, change,
    pending, dismiss: () => setPending(undefined), choose, confirm,
  };
}
