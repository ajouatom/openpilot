// Live-label helpers for carrot-badge-template.svg.
// No framework or build step: operates on a single inline SVG element.

const FIT_KEYS = ['top', 'bottom'];
const pendingFontRefit = new WeakSet();

function labelPair(svg) {
  return {
    top: svg.querySelector('[data-badge-label="top"]') || svg.querySelector('#badge-label-top'),
    bottom:
      svg.querySelector('[data-badge-label="bottom"]') || svg.querySelector('#badge-label-bottom'),
  };
}

function arcFor(svg, text) {
  const href = text.querySelector('textPath')?.getAttribute('href') || '';
  const id = href.startsWith('#') ? href.slice(1) : '';
  return id ? svg.querySelector(`#${CSS.escape(id)}`) : null;
}

function cleanLabel(value, fallback) {
  const text = String(value ?? '')
    .normalize('NFC')
    .replace(/\s+/g, ' ')
    .trim()
    .toUpperCase();
  return text || fallback;
}

function fitOne(svg, text) {
  if (!text) return;
  const arc = arcFor(svg, text);
  if (!arc) return;
  const maxSize = Number(text.dataset.maxSize) || 120;
  const minSize = Number(text.dataset.minSize) || 48;
  const ratio = Number(text.dataset.fitRatio) || 0.92;
  const trackingMax = Number(text.dataset.trackingMax) || 0.055;
  const baseStroke = Number(text.dataset.stroke) || 18;
  const arcLength = arc.getTotalLength();
  if (!arcLength) return;

  text.style.letterSpacing = '0px';
  text.style.fontSize = `${maxSize}px`;
  const measured = text.getComputedTextLength();
  if (!measured) return; // hidden (display:none) — caller can refit once visible

  const available = arcLength * ratio;
  const size = measured > available ? Math.max(minSize, (maxSize * available) / measured) : maxSize;
  text.style.fontSize = `${size.toFixed(2)}px`;
  text.setAttribute('stroke-width', Math.max(6, (baseStroke * size) / maxSize).toFixed(2));

  text.style.letterSpacing = '0px';
  const length = text.getComputedTextLength();
  const chars = Math.max(1, [...(text.textContent || '').trim()].length);
  const extra = Math.max(0, available - length);
  const tracking = Math.min(size * trackingMax, extra / chars);
  text.style.letterSpacing = `${tracking.toFixed(2)}px`;
}

function fitLabels(svg) {
  for (const key of FIT_KEYS) fitOne(svg, labelPair(svg)[key]);
}

/**
 * Fit both live labels to their arcs. Call after inserting the SVG and again
 * after label changes; the helper also schedules one refit after fonts load.
 */
export function fitBadgeLabels(svg) {
  if (!svg) return;
  fitLabels(svg);
  if (typeof document !== 'undefined' && document.fonts && !pendingFontRefit.has(svg)) {
    pendingFontRefit.add(svg);
    const ready = document.fonts.load
      ? document.fonts.load('126px "Carrot Badge"').catch(() => {})
      : Promise.resolve();
    ready.then(() => document.fonts.ready).then(() => {
      pendingFontRefit.delete(svg);
      if (svg.isConnected) fitLabels(svg);
    });
  }
}

/** Read the current top/bottom label text. */
export function getBadgeLabels(svg) {
  const pair = labelPair(svg);
  return {
    top: (pair.top?.textContent || '').trim(),
    bottom: (pair.bottom?.textContent || '').trim(),
  };
}

/**
 * Replace either or both labels and refit them. Empty/whitespace values fall
 * back to the defaults carried on the SVG (data-default-top / data-default-bottom).
 * Text is uppercased to match the badge lettering.
 */
export function setBadgeLabel(svg, labels = {}) {
  const pair = labelPair(svg);
  if (!pair.top || !pair.bottom) return null;
  const current = getBadgeLabels(svg);
  const defaults = {
    top: (svg.dataset.defaultTop || current.top || '').trim(),
    bottom: (svg.dataset.defaultBottom || current.bottom || '').trim(),
  };
  const top = cleanLabel(labels.top ?? current.top, defaults.top);
  const bottom = cleanLabel(labels.bottom ?? current.bottom, defaults.bottom);
  for (const [key, text] of [
    ['top', top],
    ['bottom', bottom],
  ]) {
    const node = pair[key].querySelector('textPath');
    if (node) node.textContent = text;
  }
  svg.setAttribute('aria-label', `${top} ${bottom} badge`);
  const title = svg.querySelector('title');
  if (title) title.textContent = `${top} ${bottom} badge`;
  fitBadgeLabels(svg);
  return { top, bottom };
}
