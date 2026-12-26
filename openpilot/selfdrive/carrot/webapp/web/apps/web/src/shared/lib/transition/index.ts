// A newer transition cancels the older animation, but both DOM updates run.
// Only a superseded animation, a turned phone or a hidden page may end one early.
const ended = (error: unknown) => error instanceof DOMException
  && (error.name === 'AbortError' || /viewport|visibility/i.test(error.message));

export function beginViewTransition(update: () => void): ViewTransition {
  const transition = document.startViewTransition(update);
  void transition.ready.catch((error: unknown) => {
    if (!ended(error)) throw error;
  });
  return transition;
}
