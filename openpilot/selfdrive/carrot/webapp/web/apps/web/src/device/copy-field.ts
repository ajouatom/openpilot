// HTTP LAN pages cannot rely on the Async Clipboard API. Keep the value
// selected for the browser's own Copy action when automatic copying fails.
export function copyField(input: HTMLInputElement | HTMLTextAreaElement, value: string): boolean {
  const previous = document.activeElement;
  input.value = value;
  input.focus();
  input.select();
  if (!value || document.activeElement !== input || input.selectionStart !== 0 || input.selectionEnd !== value.length) return false;
  try {
    if (!document.execCommand('copy')) return false;
  } catch {
    return false;
  }
  if (previous instanceof HTMLElement) previous.focus({ preventScroll: true });
  return true;
}
