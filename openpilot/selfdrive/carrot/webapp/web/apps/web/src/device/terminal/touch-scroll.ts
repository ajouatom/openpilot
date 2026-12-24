/** How fast a flick slows down, in milliseconds, and the speed at which it ends. */
const glide = 325;
const rest = 0.02;

/**
 * xterm 6 scrolls by wheel only. Move the text with one finger instead, without
 * focusing the terminal, so that reading does not open the keyboard.
 */
export function touchScroll(screen: HTMLElement, rowHeight: () => number, scroll: (lines: number) => void) {
  let y = 0;
  let at = 0;
  let speed = 0;
  let left = 0;
  let frame = 0;

  function move(pixels: number) {
    const height = rowHeight();
    if (!height) return;
    left += pixels;
    const lines = Math.trunc(left / height);
    left -= lines * height;
    if (lines) scroll(lines);
  }

  function start(event: TouchEvent) {
    cancelAnimationFrame(frame);
    y = event.touches[0]!.clientY;
    at = event.timeStamp;
    speed = left = 0;
  }

  function drag(event: TouchEvent) {
    if (event.touches.length !== 1) return start(event);
    const next = event.touches[0]!.clientY;
    speed = (y - next) / Math.max(1, event.timeStamp - at);
    move(y - next);
    y = next;
    at = event.timeStamp;
  }

  function end(event: TouchEvent) {
    // A finger that rested before it left does not flick.
    if (event.touches.length || event.timeStamp - at > 50) return;
    let before = performance.now();
    const step = (now: number) => {
      const passed = Math.max(0, now - before);
      before = now;
      move(speed * passed);
      speed *= Math.exp(-passed / glide);
      if (Math.abs(speed) > rest) frame = requestAnimationFrame(step);
    };
    frame = requestAnimationFrame(step);
  }

  screen.addEventListener('touchstart', start, { passive: true });
  screen.addEventListener('touchmove', drag, { passive: true });
  screen.addEventListener('touchend', end);
  return () => {
    cancelAnimationFrame(frame);
    screen.removeEventListener('touchstart', start);
    screen.removeEventListener('touchmove', drag);
    screen.removeEventListener('touchend', end);
  };
}
