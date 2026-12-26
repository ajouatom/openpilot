import { createEffect } from 'solid-js';

/**
 * The first and last clip disable the button that was used, and browsers drop its focus only a frame later.
 * The picture takes it, so the keyboard stays in the player.
 */
export function keepPlayerFocus(index: () => number, stage: () => HTMLElement) {
  createEffect(index, () => {
    const frame = requestAnimationFrame(() => {
      const { activeElement } = document;
      if (activeElement === document.body || activeElement?.matches(':disabled') && stage().contains(activeElement))
        stage().querySelector<HTMLElement>('.log-player__surface')?.focus();
    });
    return () => cancelAnimationFrame(frame);
  });
}
