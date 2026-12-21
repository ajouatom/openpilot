// Shared idle interval for controls drawn over the driving stage or expanded video.
export const STAGE_CONTROLS_IDLE_MS = 4000;

// A newer transition cancels the older animation, but both DOM updates run.
// Only the superseded animation's ready promise is expected to abort.
export function beginViewTransition(update: () => void): ViewTransition {
  const transition = document.startViewTransition(update);
  void transition.ready.catch((error: unknown) => {
    if (!(error instanceof DOMException && error.name === 'AbortError')) throw error;
  });
  return transition;
}

export { mockMs, readWebMock } from './mock';
export type { WebMockConfig } from './mock';
