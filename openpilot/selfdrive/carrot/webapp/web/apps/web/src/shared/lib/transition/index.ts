// A newer transition cancels the older animation, but both DOM updates run.
// Only the superseded animation's ready promise is expected to abort.
export function beginViewTransition(update: () => void): ViewTransition {
  const transition = document.startViewTransition(update);
  void transition.ready.catch((error: unknown) => {
    if (!(error instanceof DOMException && error.name === 'AbortError')) throw error;
  });
  return transition;
}
