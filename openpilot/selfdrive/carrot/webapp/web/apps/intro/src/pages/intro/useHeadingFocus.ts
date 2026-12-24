import { createEffect, onSettled } from 'solid-js';

// The first step in a document load needs no forced focus (the browser and
// screen reader already start at the top). Later steps move focus so the new
// heading is announced.
let hasMountedStep = false;

/**
 * Moves focus to the step heading after in-app navigation so screen readers
 * announce the new step. The heading is not an interactive control; the focus
 * ring only appears when the navigation was keyboard-driven.
 */
export function useHeadingFocus(substep?: () => string) {
  let heading: HTMLHeadingElement | undefined;
  // Query-only navigation reuses the current step. Ignore initial render.
  if (substep) {
    let previous = substep();
    createEffect(substep, (next) => {
      if (next !== previous) heading?.focus();
      previous = next;
    });
  }
  onSettled(() => {
    if (!hasMountedStep) {
      hasMountedStep = true;
      return;
    }
    heading?.focus({ preventScroll: true });
  });
  return (element: HTMLHeadingElement) => {
    heading = element;
  };
}
