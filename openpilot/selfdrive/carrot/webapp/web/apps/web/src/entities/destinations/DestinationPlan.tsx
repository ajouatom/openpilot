import { For, Show, createSignal, createUniqueId, onSettled } from 'solid-js';
import type { Destination } from './index';

const roads = [
  'M-20 80 L675 35 M-20 141 L663 94 M-10 203 L680 155 M-10 262 L690 212 M-20 350 L93 334 L166 280 L222 246',
  'M55 -10 L83 261 L91 334 L113 440 M171 -15 L188 189 L222 246 L236 435 M285 -10 L304 181 L310 240 L276 384 L227 433',
  'M362 -20 L388 234 L399 282 Q448 327 403 349 T420 450 M518 -20 L538 165 L557 250 L665 357',
  'M-10 396 L166 280 L300 306 L399 282 L557 250 L660 260 M638 -20 L532 104 L450 113 L386 174 L310 240',
];

export function DestinationPlan(props: { place: Destination | null; progress?: number }) {
  const id = createUniqueId();
  let route: SVGPathElement | undefined;
  let map: SVGSVGElement | undefined;
  // The mock plan stretches to fit each pane. Keep the navigation symbols round.
  const [symbolScale, setSymbolScale] = createSignal('');
  onSettled(() => {
    if (!map || props.progress === undefined) return;
    const view = map.viewBox.baseVal;
    const resize = new ResizeObserver(([{ contentRect: { width, height } }]) => {
      if (width && height) setSymbolScale(`scale(${view.width / width} ${view.height / height})`);
    });
    resize.observe(map);
    return () => resize.disconnect();
  });
  const marker = () => {
    const progress = props.progress;
    const place = props.place;
    if (!place || !route || !progress) return 'translate(310 240)';
    const point = route.getPointAtLength(route.getTotalLength() * progress);
    return 'translate(' + point.x + ' ' + point.y + ')';
  };
  return (
      <svg ref={map} viewBox="0 0 640 420" preserveAspectRatio="none" aria-hidden="true">
        <defs>
          <pattern id={id + '-blocks'} width="83" height="61" patternUnits="userSpaceOnUse" patternTransform="rotate(-4)">
            <path d="M0 0H83V61H0Z M34 0V61 M0 37H83 M57 0V37" stroke="var(--cw-bg-surface)" stroke-width="4" fill="none" />
            <path d="M0 18H34 M62 37V61" stroke="var(--cw-bg-surface)" stroke-width="2" />
          </pattern>
          <g id={id + '-roads'}>
            <For each={roads}>{(road) => <path d={road} />}</For>
          </g>
        </defs>
        <rect width="640" height="420" fill={'url(#' + id + '-blocks)'} />
        <g fill="color-mix(in oklab, var(--cw-status-success-fg) 32%, var(--cw-bg-surface))">
          <path d="M264 420 Q290 360 315 366 T347 337 Q359 295 414 307 T470 331 Q556 310 608 428Z" />
          <path d="M100 0H249L245 46L111 56Z M306 0H439L418 41L372 34L353 48L320 41Z" />
          <path d="M566 75L593 33L640 10V78Z M2 172L47 164L53 191L2 194Z M250 211L281 209L285 231L254 233Z" />
        </g>
        <g fill="none" stroke-linejoin="round">
          <path d="M260 -10L265 115Q267 151 314 145L512 133Q585 122 647 149" stroke="var(--cw-status-success-fg)" stroke-width="9" opacity=".55" />
          <path d="M-8 2Q58 66 31 156T53 336L35 430" stroke="var(--cw-border-strong)" stroke-width="5" />
          <path d="M-8 2Q58 66 31 156T53 336L35 430" stroke="var(--cw-bg-surface)" stroke-width="3" stroke-dasharray="8 3" />
          <use href={'#' + id + '-roads'} stroke="var(--cw-border-default)" stroke-width="13" />
          <use href={'#' + id + '-roads'} stroke="var(--cw-bg-surface)" stroke-width="10" />
          <Show when={props.place}>{(place) =>
            <path ref={route} class="destination-map__route" vector-effect="non-scaling-stroke" d={place().route} stroke="var(--cw-accent-bg-default)" stroke-width="8" stroke-linecap="round" />
          }</Show>
        </g>
        <Show when={props.progress !== undefined}>
          <Show when={props.place}>{(place) =>
            <circle transform={`translate(${place().point.join(' ')}) ${symbolScale()}`} r="10" fill="var(--cw-accent-bg-default)" stroke="var(--cw-bg-surface)" stroke-width="4" />
          }</Show>
          <g transform={marker() + ' ' + symbolScale()}>
            <circle r="18" fill="var(--cw-fg-default)" stroke="var(--cw-bg-surface)" stroke-width="4" />
            <path d="M0 -10L8 8L0 4L-8 8Z" fill="var(--cw-bg-surface)" />
          </g>
        </Show>
      </svg>
  );
}
