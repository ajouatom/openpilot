import { onCleanup, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import './scroll-strip.css';

interface ScrollStripProps {
  label: string;
  class?: string;
  children: JSX.Element;
}

/** One row of controls. Fade only the edges that have more content. */
export function ScrollStrip(props: ScrollStripProps) {
  let viewport!: HTMLDivElement;
  let row!: HTMLDivElement;

  onSettled(() => {
    function updateEdges() {
      const end = viewport.scrollWidth - viewport.clientWidth;
      // Safari can overscroll either edge. Round fractional positions at rest.
      const left = Math.min(end, Math.max(0, Math.round(viewport.scrollLeft)));
      viewport.style.setProperty('--_strip-before', left + 'px');
      viewport.style.setProperty('--_strip-after', (end - left) + 'px');
    }

    function wheel(event: WheelEvent) {
      if (event.ctrlKey || event.metaKey || event.shiftKey || event.deltaX || !event.deltaY) return;
      const { scrollLeft, scrollWidth, clientWidth } = viewport;
      if (event.deltaY < 0 ? scrollLeft <= 0 : scrollLeft + clientWidth >= scrollWidth) return;
      const unit = event.deltaMode === WheelEvent.DOM_DELTA_PAGE ? clientWidth
        : event.deltaMode === WheelEvent.DOM_DELTA_LINE ? row.clientHeight : 1;
      event.preventDefault();
      viewport.scrollLeft += event.deltaY * unit;
    }

    const observer = new ResizeObserver(updateEdges);
    observer.observe(viewport);
    observer.observe(row);
    viewport.addEventListener('scroll', updateEdges, { passive: true });
    viewport.addEventListener('wheel', wheel, { passive: false });
    updateEdges();
    onCleanup(() => {
      observer.disconnect();
      viewport.removeEventListener('scroll', updateEdges);
      viewport.removeEventListener('wheel', wheel);
    });
  });

  return (
    <div ref={viewport} class={'scroll-strip ' + (props.class ?? '')} role="group" aria-label={props.label}>
      <div class="scroll-strip__row" ref={row}>{props.children}</div>
    </div>
  );
}
