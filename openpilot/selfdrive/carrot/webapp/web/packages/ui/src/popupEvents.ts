import { registerDismissLayer } from './dismissLayer';

/** A trigger and its popup share a wrapper, including in the native top layer. */
export function watchPopup(
  panel: HTMLElement,
  close: (restoreFocus: boolean) => void,
  onViewportChange: (event: Event) => void,
) {
  const wrapper = panel.parentElement;
  const dialog = panel.closest('dialog');
  const controller = new AbortController();
  const { signal } = controller;
  const unregister = registerDismissLayer(() => close(true));
  const capture = { capture: true, signal };
  const onOutside = (event: Event) => {
    if (event.target instanceof Node && !wrapper?.contains(event.target)) close(false);
  };
  document.addEventListener('pointerdown', onOutside, capture);
  document.addEventListener('focusin', onOutside, capture);
  // System Back can request cancellation without sending an Escape key.
  dialog?.addEventListener('cancel', (event) => {
    if (event.target !== dialog) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    close(true);
  }, capture);
  dialog?.addEventListener('close', () => {
    if (!dialog.open) close(false);
  }, { signal });
  window.addEventListener('resize', onViewportChange, { signal });
  window.addEventListener('scroll', (event) => {
    if (event.target instanceof Node && panel.contains(event.target)) return;
    onViewportChange(event);
  }, capture);
  return () => {
    unregister();
    controller.abort();
  };
}
