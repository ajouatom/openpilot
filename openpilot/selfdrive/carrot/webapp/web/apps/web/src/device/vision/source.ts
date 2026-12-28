import { createSignal, onCleanup, onSettled } from 'solid-js';
import { visionConfig, visionFailure, visionSnapshot, visionStatus, type VisionConfig, type VisionStatus } from '@carrot/protocol';

type Camera = 'wide' | 'road';
type Failure = Exclude<ReturnType<typeof visionFailure>, 'cancelled'>;
const statusDelay = 500;
const reconnectDelay = 5000;

// Poll the small status response only. A JPEG is a still image, requested once
// per available camera or on demand. Never refresh the photo under an edit.
export function createVisionSource() {
  const [status, setStatus] = createSignal<VisionStatus>();
  const [error, setError] = createSignal<Failure>();
  const [camera, setCamera] = createSignal<Camera>('wide');
  const [photo, setPhoto] = createSignal<string>();
  const [frames, setFrames] = createSignal({ wide: 0, road: 0 });
  const [photoError, setPhotoError] = createSignal<Failure>();
  const [loading, setLoading] = createSignal(false);
  const [areas, setAreas] = createSignal<VisionConfig>();
  let reading: AbortController | undefined;
  let capture: AbortController | undefined;
  let timer: number | undefined;
  let paused = false;
  let drawn: AbortController | undefined;

  // Saved regions change only through the editor. Without them the photo still stands on its own.
  function readAreas() {
    if (drawn) return;
    const controller = drawn = new AbortController();
    visionConfig(controller.signal).then(config => {
      if (!controller.signal.aborted) setAreas(config ?? undefined);
    }, () => {
      if (drawn === controller) drawn = undefined;
    });
  }

  function available(stream = camera(), data = status()) {
    return stream === 'wide' ? data?.camera.available : data?.lane.cameraAvailable;
  }

  function release() {
    capture?.abort();
    capture = undefined;
    setLoading(false);
    const url = photo();
    if (url) URL.revokeObjectURL(url);
    setPhoto(undefined);
    setPhotoError(undefined);
  }

  async function captureFrame(stream: Camera) {
    if (paused || document.hidden || capture) return;
    const controller = capture = new AbortController();
    setLoading(true);
    try {
      const blob = await visionSnapshot(stream, controller.signal);
      if (controller.signal.aborted) return;
      setPhoto(URL.createObjectURL(blob));
      setFrames(old => ({ ...old, [stream]: old[stream] + 1 }));
    } catch (cause) {
      const failure = visionFailure(cause);
      if (!controller.signal.aborted && failure !== 'cancelled') setPhotoError(failure);
    } finally {
      if (capture === controller) {
        capture = undefined;
        setLoading(false);
      }
    }
  }

  function refresh() {
    if (!available() || capture) return;
    release();
    void captureFrame(camera());
  }

  function select(value: string) {
    if ((value !== 'wide' && value !== 'road') || camera() === value) return;
    release();
    setCamera(value);
    if (available(value)) void captureFrame(value);
  }

  function stop() {
    clearTimeout(timer);
    reading?.abort();
    reading = undefined;
    if (capture) release();
  }

  async function poll() {
    if (paused || document.hidden || reading) return;
    clearTimeout(timer);
    const controller = reading = new AbortController();
    let delay = statusDelay;
    try {
      const data = await visionStatus(controller.signal);
      if (controller.signal.aborted) return;
      setError(undefined);
      setStatus(data);
      readAreas();
      if (!available(camera(), data)) release();
      else if (!photo() && !photoError()) void captureFrame(camera());
    } catch (cause) {
      const failure = visionFailure(cause);
      if (controller.signal.aborted || failure === 'cancelled') return;
      release();
      setStatus(undefined);
      setError(failure);
      delay = reconnectDelay;
    } finally {
      if (reading === controller) {
        reading = undefined;
        timer = window.setTimeout(poll, delay);
      }
    }
  }

  function pause(value: boolean) {
    paused = value;
    if (value) stop();
    else void poll();
  }

  function visibility() {
    if (document.hidden) stop();
    else void poll();
  }
  onSettled(() => {
    document.addEventListener('visibilitychange', visibility);
    void poll();
  });
  onCleanup(() => {
    document.removeEventListener('visibilitychange', visibility);
    stop();
    release();
    drawn?.abort();
  });

  return {
    status, error, camera, areas, photo, frame: () => frames()[camera()], photoError, available, loading, refresh, select, pause,
    retry() { setError(undefined); void poll(); },
    reloadAreas() { drawn?.abort(); drawn = undefined; },
    accept(data: VisionStatus) { setStatus(data); },
    invalidPhoto(url: string) {
      if (photo() === url) {
        release();
        setPhotoError('invalid');
      }
    },
  };
}
