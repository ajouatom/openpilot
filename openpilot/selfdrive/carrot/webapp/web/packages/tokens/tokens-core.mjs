// Shared token parsing/formatting/validation helpers (zero dependencies).
// Sources follow DTCG 2025.10 structured values for color/dimension/duration/cubicBezier;
// shadow/composite values remain CSS strings (documented partial conformance).

export const SRC_FILES = {
  primitive: 'primitive.tokens.json',
  dark: 'semantic.dark.tokens.json',
  light: 'semantic.light.tokens.json',
  high: 'semantic.high.tokens.json',
};

export const COMPONENT_DIR = 'components';

export const RULE_VERSION = '0.2.0';

const PURE_REF = /^\{([^{}]+)\}$/;
const ANY_REF = /\{([^{}]+)\}/g;

export const toVarName = (tokenPath) => `--cw-${tokenPath.replace(/\./g, '-')}`;

export function flattenTokens(root) {
  const out = new Map();
  const walk = (node, prefix, inheritedType) => {
    if (Array.isArray(node) || node === null || typeof node !== 'object') return;
    for (const [key, value] of Object.entries(node)) {
      if (key.startsWith('$')) continue;
      if (value && typeof value === 'object' && !Array.isArray(value)) {
        const type = value.$type ?? inheritedType;
        if ('$value' in value) {
          const tokenPath = [...prefix, key].join('.');
          out.set(tokenPath, {
            type,
            value: value.$value,
            description: value.$description,
          });
        } else {
          walk(value, [...prefix, key], type);
        }
      }
    }
  };
  walk(root, [], undefined);
  return out;
}

export function assertSameKeys(a, b, label) {
  const ak = [...a.keys()].sort();
  const bk = [...b.keys()].sort();
  const onlyA = ak.filter((k) => !b.has(k));
  const onlyB = bk.filter((k) => !a.has(k));
  if (onlyA.length || onlyB.length) {
    throw new Error(
      `${label}: key mismatch\n  only left: ${onlyA.slice(0, 10).join(', ') || '-'}\n  only right: ${onlyB.slice(0, 10).join(', ') || '-'}`,
    );
  }
}

const fmt = (n, digits = 5) => {
  if (typeof n !== 'number' || !Number.isFinite(n)) throw new Error(`Not a finite number: ${n}`);
  const v = Number(n.toFixed(digits));
  return Object.is(v, -0) ? '0' : String(v);
};

export function colorToCss(color) {
  if (!color || typeof color !== 'object' || !Array.isArray(color.components) || color.components.length !== 3) {
    throw new Error(`Invalid structured color: ${JSON.stringify(color)}`);
  }
  const alpha = color.alpha === undefined || color.alpha === 1 || color.alpha === 'none' ? '' : ` / ${fmt(color.alpha)}`;
  if (color.colorSpace === 'oklch') {
    return `oklch(${color.components.map((c) => fmt(c, 5)).join(' ')}${alpha})`;
  }
  if (color.colorSpace === 'srgb') {
    return `rgb(${color.components.map((c) => fmt(c * 255, 3)).join(' ')}${alpha})`;
  }
  if (color.colorSpace === 'display-p3') {
    return `color(display-p3 ${color.components.map((c) => fmt(c, 5)).join(' ')}${alpha})`;
  }
  throw new Error(`Unsupported colorSpace: ${color.colorSpace}`);
}

export function formatCssValue(token) {
  const { type, value } = token;
  if (typeof value === 'string') {
    if (type === 'fontWeight' && /^\d+$/.test(value)) return value;
    return value;
  }
  if (type === 'color') return colorToCss(value);
  if (type === 'dimension' || type === 'duration') {
    if (value && typeof value === 'object' && 'value' in value && 'unit' in value) {
      return `${fmt(value.value)}${value.unit}`;
    }
  }
  if (type === 'cubicBezier') {
    if (Array.isArray(value) && value.length === 4) return `cubic-bezier(${value.map((n) => fmt(n)).join(', ')})`;
  }
  if (type === 'number' || type === 'fontWeight' || type === 'opacity') {
    if (typeof value === 'number') return fmt(value);
  }
  if (typeof value === 'number') return fmt(value);
  throw new Error(`Unsupported token value for ${type}: ${JSON.stringify(value)}`);
}

export function collectRefs(value) {
  if (typeof value !== 'string') return [];
  const refs = [];
  for (const m of value.matchAll(ANY_REF)) refs.push(m[1]);
  return refs;
}

export function isPureRef(value) {
  return typeof value === 'string' && PURE_REF.test(value);
}

export function refTarget(value) {
  const m = PURE_REF.exec(value);
  return m ? m[1] : null;
}

export function validateTokenShapes(layer, map) {
  for (const [key, token] of map) {
    if (!token.type) throw new Error(`${layer}.${key}: missing $type`);
    if (token.value === undefined) throw new Error(`${layer}.${key}: missing $value`);
    if (token.type === 'color' && typeof token.value !== 'string' && !isColorObject(token.value)) {
      throw new Error(`${layer}.${key}: invalid color value`);
    }
    if (token.type === 'dimension' || token.type === 'duration') {
      const v = token.value;
      if (typeof v === 'string') {
        if (!isPureRef(v)) throw new Error(`${layer}.${key}: ${token.type} string must be a reference or {value,unit} object`);
      } else if (!v || typeof v !== 'object' || typeof v.value !== 'number' || !['px', 'rem', 'em', 'ms', 's'].includes(v.unit)) {
        throw new Error(`${layer}.${key}: invalid ${token.type} object`);
      }
    }
    if (token.type === 'cubicBezier' && typeof token.value !== 'string' && !(Array.isArray(token.value) && token.value.length === 4)) {
      throw new Error(`${layer}.${key}: invalid cubicBezier`);
    }
  }
}

export function isColorObject(v) {
  return Boolean(v && typeof v === 'object' && typeof v.colorSpace === 'string' && Array.isArray(v.components) && v.components.length === 3);
}

export function formatValueByType(type, rawValue) {
  return formatCssValue({ type, value: rawValue });
}

export function resolvePrimitive(prim, key, stack = []) {
  if (!prim.has(key)) throw new Error(`Unknown primitive reference {${key}} (${stack.join(' -> ') || 'root'})`);
  if (stack.includes(key)) throw new Error(`Circular primitive reference: ${[...stack, key].join(' -> ')}`);
  const token = prim.get(key);
  if (isPureRef(token.value)) {
    const ref = refTarget(token.value);
    const resolved = resolvePrimitive(prim, ref, [...stack, key]);
    return { ...token, value: resolved.value };
  }
  if (typeof token.value === 'string' && token.value.includes('{')) {
    throw new Error(`primitive.${key}: composite references are not supported`);
  }
  return token;
}

export function resolveSemantic(prim, sem, key, stack = []) {
  if (!sem.has(key)) throw new Error(`Unknown semantic reference {${key}} (${stack.join(' -> ') || 'root'})`);
  const token = sem.get(key);
  if (isPureRef(token.value)) {
    const ref = refTarget(token.value);
    if (!prim.has(ref)) {
      throw new Error(`semantic.${key}: reference {${ref}} must point to a primitive token`);
    }
    const resolved = resolvePrimitive(prim, ref);
    return { type: token.type, value: resolved.value };
  }
  const refs = collectRefs(token.value);
  if (refs.length) {
    if (refs.length === 1 && isPureRef(token.value)) {
      return resolveSemantic(prim, sem, refTarget(token.value), [...stack, key]);
    }
    throw new Error(`semantic.${key}: embedded references are not supported (${token.value})`);
  }
  return token;
}

export function mergeSemantic(base, overlay) {
  const out = new Map(base);
  for (const [key, token] of overlay) out.set(key, token);
  return out;
}

export function validateSemanticOverrides(prim, base, overlay, label) {
  for (const [key, token] of overlay) {
    if (!base.has(key)) throw new Error(`${label}.${key}: override key is not part of the semantic theme`);
    if (token.type !== 'color') throw new Error(`${label}.${key}: contrast overrides must be color tokens`);
    const refs = collectRefs(token.value);
    for (const ref of refs) {
      if (!prim.has(ref)) throw new Error(`${label}.${key}: reference {${ref}} must point to a primitive token`);
    }
    resolveSemantic(prim, overlay, key);
  }
}

export function validateGraph(prim, semDark, semLight, comp) {
  validateTokenShapes('primitive', prim);
  validateTokenShapes('semantic.dark', semDark);
  validateTokenShapes('semantic.light', semLight);
  validateTokenShapes('component', comp);
  assertSameKeys(semDark, semLight, 'semantic dark/light');

  for (const [key, token] of prim) {
    const refs = collectRefs(token.value);
    for (const ref of refs) {
      if (!isPureRef(token.value)) throw new Error(`primitive.${key}: embedded references are not supported`);
      resolvePrimitive(prim, ref, [key]);
    }
  }

  for (const [label, sem] of [
    ['semantic.dark', semDark],
    ['semantic.light', semLight],
  ]) {
    for (const [key, token] of sem) {
      const refs = collectRefs(token.value);
      for (const ref of refs) {
        if (!prim.has(ref)) throw new Error(`${label}.${key}: reference {${ref}} must point to a primitive token`);
      }
      resolveSemantic(prim, sem, key);
    }
  }

  const compKeys = new Set(comp.keys());
  const semKeys = new Set(semDark.keys());
  const primKeys = new Set(prim.keys());
  for (const [key, token] of comp) {
    for (const ref of collectRefs(token.value)) {
      if (compKeys.has(ref) || semKeys.has(ref)) continue;
      if (primKeys.has(ref)) {
        throw new Error(`component.${key}: direct primitive reference {${ref}} is forbidden; add/use a semantic token`);
      }
      throw new Error(`component.${key}: unknown reference {${ref}}`);
    }
  }

  // component -> component cycles
  const visit = (key, stack = []) => {
    if (stack.includes(key)) throw new Error(`Circular component reference: ${[...stack, key].join(' -> ')}`);
    const token = comp.get(key);
    for (const ref of collectRefs(token.value)) {
      if (compKeys.has(ref)) visit(ref, [...stack, key]);
    }
  };
  for (const key of comp.keys()) visit(key);
}

export function formatComponentCss(comp, key) {
  const token = comp.get(key);
  if (typeof token.value === 'string') {
    return token.value.replace(ANY_REF, (_, ref) => `var(${toVarName(ref)})`);
  }
  return formatCssValue(token);
}

// ---------- color parsing / WCAG contrast ----------

export function hexToRgb(hex) {
  let h = hex.trim().toLowerCase();
  if (!h.startsWith('#')) throw new Error(`Not a hex color: ${hex}`);
  h = h.slice(1);
  if (h.length === 3) h = [...h].map((c) => c + c).join('');
  if (h.length !== 6 && h.length !== 8) throw new Error(`Unsupported hex color: ${hex}`);
  const r = Number.parseInt(h.slice(0, 2), 16);
  const g = Number.parseInt(h.slice(2, 4), 16);
  const b = Number.parseInt(h.slice(4, 6), 16);
  const a = h.length === 8 ? Number.parseInt(h.slice(6, 8), 16) / 255 : 1;
  return { r, g, b, a };
}

function srgbToLinear(c) {
  const x = c / 255;
  return x <= 0.04045 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4;
}

function oklchToSrgb(L, C, H) {
  const hr = (H * Math.PI) / 180;
  const a = C * Math.cos(hr);
  const b = C * Math.sin(hr);
  const l_ = L + 0.3963377774 * a + 0.2158037573 * b;
  const m_ = L - 0.1055613458 * a - 0.0638541728 * b;
  const s_ = L - 0.0894841775 * a - 1.291485548 * b;
  const l = l_ ** 3;
  const m = m_ ** 3;
  const s = s_ ** 3;
  const lr = 4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s;
  const lg = -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s;
  const lb = -0.0041960863 * l - 0.7034186147 * m + 1.707614701 * s;
  const gamma = (v) => {
    const c = Math.max(0, Math.min(1, v));
    return Math.round((c <= 0.0031308 ? 12.92 * c : 1.055 * c ** (1 / 2.4) - 0.055) * 255);
  };
  return { r: gamma(lr), g: gamma(lg), b: gamma(lb) };
}

export function parseColorToken(value) {
  if (typeof value === 'string') {
    const v = value.trim();
    if (v === 'transparent') return { r: 0, g: 0, b: 0, a: 0 };
    if (v.startsWith('#')) return hexToRgb(v);
    const m = v.match(/^rgba?\(([^)]+)\)$/);
    if (m) {
      const parts = m[1].split(/[,\s/]+/).filter(Boolean).map(Number);
      if (parts.length < 3) throw new Error(`Invalid rgb(): ${value}`);
      return { r: parts[0], g: parts[1], b: parts[2], a: parts[3] ?? 1 };
    }
    throw new Error(`Unsupported color string: ${value}`);
  }
  if (isColorObject(value)) {
    const alpha = value.alpha === undefined || value.alpha === 'none' ? 1 : Number(value.alpha);
    // Match colorToCss: structured components are authoritative. A hex
    // annotation may be rounded and must never override the rendered color.
    if (value.colorSpace === 'srgb') {
      const [r, g, b] = value.components.map((c) => Math.max(0, Math.min(1, Number(c))) * 255);
      return { r, g, b, a: alpha };
    }
    if (value.colorSpace === 'oklch') {
      const [L, C, H] = value.components.map(Number);
      const rgb = oklchToSrgb(L, C, H);
      return { ...rgb, a: alpha };
    }
    if (value.hex) return { ...hexToRgb(value.hex), a: alpha };
  }
  throw new Error(`Unsupported color value: ${JSON.stringify(value)}`);
}

export function relativeLuminance({ r, g, b }) {
  return 0.2126 * srgbToLinear(r) + 0.7152 * srgbToLinear(g) + 0.0722 * srgbToLinear(b);
}

export function compositeOver(fg, bg) {
  const a = fg.a ?? 1;
  return {
    r: fg.r * a + bg.r * (1 - a),
    g: fg.g * a + bg.g * (1 - a),
    b: fg.b * a + bg.b * (1 - a),
    a: 1,
  };
}

export function contrastRatio(fg, bg) {
  if ((bg.a ?? 1) < 1) throw new Error('Background color for contrast check must be opaque');
  const composed = compositeOver(fg, bg);
  const l1 = relativeLuminance(composed);
  const l2 = relativeLuminance(bg);
  return (Math.max(l1, l2) + 0.05) / (Math.min(l1, l2) + 0.05);
}

export function resolveColorByKey(prim, sem, comp, key, stack = []) {
  if (sem.has(key)) {
    const resolved = resolveSemantic(prim, sem, key);
    return parseColorToken(resolved.value);
  }
  if (comp.has(key)) {
    if (stack.includes(key)) throw new Error(`Circular color reference: ${[...stack, key].join(' -> ')}`);
    const token = comp.get(key);
    if (isPureRef(token.value)) {
      return resolveColorByKey(prim, sem, comp, refTarget(token.value), [...stack, key]);
    }
    if (typeof token.value === 'string') {
      return parseColorToken(token.value.replace(ANY_REF, (_, ref) => `{${ref}}`));
    }
    return parseColorToken(token.value);
  }
  throw new Error(`Unknown color token ${key} (${stack.join(' -> ') || 'root'})`);
}

export function resolveSemanticColors(prim, semantic) {
  const out = new Map();
  for (const [key, token] of semantic) {
    if (token.type !== 'color') continue;
    const resolved = resolveSemantic(prim, semantic, key);
    out.set(key, parseColorToken(resolved.value));
  }
  return out;
}

// ---------- contrast pairs ----------
export function contrastPairs() {
  const pairs = [];
  const add = (fg, bg, min) => pairs.push([fg, bg, min]);

  // text on surfaces
  for (const fg of ['fg.default', 'fg.muted', 'fg.subtle']) {
    for (const bg of ['bg.surface', 'bg.canvas', 'bg.raised', 'bg.inset']) add(fg, bg, 4.5);
  }
  // accent text on surfaces
  for (const bg of ['bg.surface', 'bg.canvas', 'bg.raised', 'bg.inset', 'bg.hover', 'bg.active']) add('accent.fg.default', bg, 4.5);
  for (const [bg, min] of [
    ['accent.bg.default', 4.5],
    ['accent.bg.hover', 4.5],
    ['accent.bg.active', 4.5],
  ])
    add('fg.on-accent', bg, min);
  // danger surfaces
  for (const bg of ['danger.bg.default', 'danger.bg.hover', 'danger.bg.active']) add('fg.on-danger', bg, 4.5);
  // accent soft / status pairs
  add('accent.soft.fg', 'accent.soft.bg', 4.5);
  add('selection.fg', 'selection.bg', 4.5);
  // fixed brand stage focus + HUD overlay (dark in both themes)
  add('stage.focus', 'stage.bg', 3);
  for (const fg of ['hud.text', 'hud.text-dim', 'hud.accent', 'hud.path', 'hud.lead', 'hud.ok', 'hud.warning', 'hud.danger', 'hud.steer']) {
    add(fg, 'hud.scrim', 4.5);
  }
  add('hud.lane', 'hud.scrim', 3);
  // data visualisation
  for (const fg of ['viz.axis', 'viz.label']) add(fg, 'viz.bg', 4.5);
  for (const s of ['1', '2', '3', '4', '5']) add(`viz.series.${s}`, 'viz.bg', 3);
  // fixed brand stage (dark in both themes)
  add('stage.fg', 'stage.bg', 4.5);
  add('stage.fg-muted', 'stage.bg', 4.5);
  for (const status of ['success', 'warning', 'danger']) {
    add(`status.${status}.fg`, `status.${status}.bg`, 4.5);
    add(`status.${status}.fg`, 'bg.surface', 4.5);
    add(`status.${status}.fg`, 'bg.raised', 4.5);
    add(`status.${status}.fg`, 'bg.inset', 4.5);
  }
  // inverse surface pair (solid graphite selected states)
  add('fg.inverse', 'bg.inverse', 4.5);
  // non-text boundaries / focus rings (3:1)
  for (const bg of ['bg.surface', 'bg.canvas', 'bg.raised', 'bg.inset']) add('focus.ring', bg, 3);
  for (const bg of ['bg.surface', 'bg.inset', 'bg.raised']) add('border.strong', bg, 3);
  // light/dark surface separation (borders, hover/active layers) — visibility floor, not WCAG text
  for (const bg of ['bg.surface', 'bg.canvas', 'bg.raised', 'bg.inset']) add('border.default', bg, 1.5);
  add('bg.hover', 'bg.surface', 1.2);
  add('bg.active', 'bg.surface', 1.3);
  add('bg.inset', 'bg.surface', 1.05);
  add('skeleton.bg', 'bg.surface', 1.05);
  add('skeleton.highlight', 'skeleton.bg', 1.2);
  add('divider.bg', 'bg.surface', 1.5);

  // component-level combinations (resolved via component token pairs)
  const componentPairs = [
    ['button.fg.primary.default', 'button.bg.primary.default'],
    ['button.fg.primary.default', 'button.bg.primary.hover'],
    ['button.fg.primary.default', 'button.bg.primary.active'],
    ['button.fg.secondary.default', 'button.bg.secondary.default'],
    ['button.fg.secondary.default', 'button.bg.secondary.hover'],
    ['button.fg.secondary.default', 'button.bg.secondary.active'],
    ['button.fg.ghost.default', 'button.bg.ghost.hover'],
    ['button.fg.ghost.default', 'button.bg.ghost.active'],
    ['button.fg.weak.default', 'button.bg.weak.default'],
    ['button.fg.weak.default', 'button.bg.weak.hover'],
    ['button.fg.weak.default', 'button.bg.weak.active'],
    ['button.fg.danger.default', 'button.bg.danger.default'],
    ['button.fg.danger.default', 'button.bg.danger.hover'],
    ['button.fg.danger.default', 'button.bg.danger.active'],
    ['icon-button.fg.clear.default', 'icon-button.bg.clear.hover'],
    ['icon-button.bg.clear.active', 'bg.surface', 1.3],
    ['icon-button.fg.fill.default', 'icon-button.bg.fill.default'],
    ['icon-button.fg.fill.default', 'icon-button.bg.fill.hover'],
    ['icon-button.fg.border.default', 'icon-button.bg.border.default'],
    ['icon-button.fg.border.default', 'icon-button.bg.border.hover'],
    ['field.fg.default', 'field.bg.default'],
    ['field.fg.placeholder', 'field.bg.default'],
    ['field.help.fg', 'bg.surface'],
    ['field.error.fg', 'bg.surface'],
    ['field.border.default', 'field.bg.default', 3],
    ['select.fg.default', 'select.bg.default'],
    ['select.fg.default', 'select.bg.hover'],
    ['select.border.default', 'select.bg.default', 3],
    ['toast.fg', 'toast.bg'],
    ['toast.action.fg', 'toast.bg'],
    ['top.title.fg', 'top.bg'],
    ['top.subtitle.fg', 'top.bg'],
    ['top.action.fg', 'top.bg'],
    ['row.title.fg', 'row.bg.default'],
    ['row.desc.fg', 'row.bg.default'],
    ['row.title.fg', 'row.bg.hover'],
    ['row.value.fg', 'row.bg.default'],
    ['dialog.title.fg', 'dialog.bg'],
    ['dialog.desc.fg', 'dialog.bg'],
    ['dialog.body.fg', 'dialog.bg'],
    // new form controls
    ['checkbox.box.mark.fg', 'checkbox.box.bg.checked'],
    ['checkbox.box.mark.fg', 'checkbox.box.bg.indeterminate'],
    ['checkbox.box.border.default', 'checkbox.box.bg.default', 3],
    ['checkbox.box.border.hover', 'checkbox.box.bg.default', 3],
    ['checkbox.label.fg', 'bg.surface'],
    ['checkbox.label.desc', 'bg.surface'],
    ['radio.circle.mark.fg', 'radio.circle.bg.selected'],
    ['radio.circle.border.default', 'radio.circle.bg.default', 3],
    ['radio.circle.border.hover', 'radio.circle.bg.default', 3],
    ['radio.label.fg', 'bg.surface'],
    ['radio.label.desc', 'bg.surface'],
    ['slider.track.fill', 'slider.track.bg', 3],
    ['slider.thumb.border', 'slider.track.bg', 3],
    ['slider.label.fg', 'bg.surface'],
    ['slider.label.desc', 'bg.surface'],
    ['slider.value.fg', 'bg.surface'],
    // navigation / overlays
    ['tabs.tab.fg.default', 'tabs.list.bg'],
    ['tabs.tab.fg.hover', 'tabs.list.bg'],
    ['tabs.tab.fg.selected', 'tabs.tab.bg.selected'],
    ['tabs.panel.fg', 'tabs.panel.bg'],
    ['menu.item.fg.default', 'menu.bg'],
    ['menu.item.fg.default', 'menu.item.bg.hover'],
    ['menu.item.fg.danger', 'menu.bg'],
    ['menu.item.fg.danger', 'menu.item.bg.hover'],
    ['menu.separator.bg', 'menu.bg', 1.5],
    ['tooltip.fg', 'tooltip.bg'],
    ['tooltip.border', 'tooltip.bg', 1.5],
    ['popover.title.fg', 'popover.bg'],
    ['popover.desc.fg', 'popover.bg'],
    // feedback / loading / containers
    ['navigation.tile.fg.default', 'navigation.rail.bg'],
    ['navigation.tile.fg.default', 'navigation.bottomnav.bg'],
    ['navigation.tile.fg.hover', 'navigation.tile.bg.hover'],
    ['navigation.tile.fg.active', 'navigation.tile.bg.active'],
    ['navigation.badge.fg', 'navigation.badge.bg'],
    ['stepper.value.fg', 'stepper.bg'],
    ['stepper.unit.fg', 'stepper.bg'],
    ['stepper.button.fg.default', 'stepper.bg'],
    ['stepper.button.fg.hover', 'stepper.button.bg.hover'],
    ['brand-lockup.name-fg', 'bg.canvas'],
    ['brand-lockup.name-fg', 'bg.inset'],
    ['brand-lockup.sub-fg', 'bg.canvas'],
    ['brand-lockup.sub-fg', 'bg.inset'],
    ['readout.value.fg', 'readout.bg'],
    ['readout.label.fg', 'readout.bg'],
    ['readout.unit.fg', 'readout.bg'],
    ['readout.meta.fg', 'readout.bg'],
    ['progress.active', 'progress.track', 3],
    ['progress.label.fg', 'bg.surface'],
    ['progress.value.fg', 'bg.surface'],
    ['spinner.active', 'spinner.track', 3],
    ['banner.neutral.fg', 'banner.neutral.bg'],
    ['banner.success.fg', 'banner.success.bg'],
    ['banner.warning.fg', 'banner.warning.bg'],
    ['banner.danger.fg', 'banner.danger.bg'],
    ['banner.action.fg', 'bg.surface'],
    ['card.title.fg', 'card.bg'],
    ['card.desc.fg', 'card.bg'],
    ['chip.fg.default', 'chip.bg.default'],
    ['chip.fg.selected', 'chip.bg.selected'],
    ['chip.border.default', 'bg.surface', 3],
    ['chip.remove.fg', 'bg.surface'],
    ['chip.remove.fg-selected', 'chip.bg.selected'],
    ['chip.remove.fg-selected', 'chip.remove.hover-bg-selected'],
    ['avatar.fg.neutral', 'avatar.bg.neutral'],
    ['avatar.fg.accent', 'avatar.bg.accent'],
    // new components: scroll-area, dropdown menu
    ['scroll-area.thumb.bg', 'scroll-area.track.bg', 3],
    ['scroll-area.thumb.hover.bg', 'scroll-area.track.bg', 3],
    ['scroll-area.thumb.active.bg', 'scroll-area.track.bg', 3],
    ['scroll-area.border', 'scroll-area.bg', 1.5],
    ['dropdown.item.fg-default', 'dropdown.menu.bg'],
    ['dropdown.item.fg-default', 'dropdown.item.bg-hover'],
    ['dropdown.item.fg-danger', 'dropdown.menu.bg'],
    ['dropdown.item.fg-danger', 'dropdown.item.bg-hover'],
    ['dropdown.shortcut.fg', 'dropdown.menu.bg'],
    ['dropdown.separator.bg', 'dropdown.menu.bg', 1.5],
    ['dropdown.check.fg', 'dropdown.menu.bg', 3],
    // accordion
    ['accordion.trigger.fg', 'accordion.trigger.bg'],
    ['accordion.trigger.fg-hover', 'accordion.trigger.bg-hover'],
    ['accordion.panel.fg', 'accordion.panel.bg'],
    ['accordion.icon.fg', 'accordion.trigger.bg', 3],
    ['accordion.item.border', 'accordion.bg', 1.3],
    // table
    ['table.head.fg', 'table.head.bg'],
    ['table.cell.fg', 'table.row.bg'],
    ['table.cell.fg', 'table.row.bg-hover'],
    ['table.cell.fg-muted', 'table.row.bg'],
    ['table.caption.fg', 'table.bg'],
    ['table.empty.fg', 'table.bg'],
    ['table.row.border', 'table.row.bg', 1.3],
    ['table.border', 'table.bg', 1.5],
    // Replay and recording controls share a fixed stage across themes.
    ['media.time.fg', 'media.panel.bg'],
    ['media.play.fg', 'media.play.bg'],
    ['media.play.fg', 'media.play.hover'],
    ['media.play.fg', 'media.play.active'],
    ['media.seek.track', 'media.panel.bg', 3],
    ['media.seek.fill', 'media.seek.track', 3],
    ['media.seek.thumb.bg', 'media.seek.thumb.border', 3],
    ['media.focus', 'media.panel.bg', 3],
    // accent/segment/chip selection states
    ['segmented.item.fg.selected', 'segmented.item.bg.selected'],
    ['segmented.item.fg.hover', 'segmented.item.bg.hover'],
    ['segmented.item.fg.default', 'segmented.bg'],
    ['chip.fg.selected', 'chip.selected.hover.bg'],
    ['chip.fg.selected', 'chip.selected.active.bg'],
    // neutral banners & status dots
    ['banner.desc.fg', 'banner.neutral.bg'],
    // row action (favorite) buttons
    ['row.action.fg.default', 'row.action.bg.hover'],
    ['row.action.fg.hover', 'row.action.bg.hover'],
    ['row.action.fg.active', 'bg.surface'],
    // link
    ['link.fg.default', 'bg.canvas'],
    ['link.fg.hover', 'bg.surface'],
    // number-field
    ['number-field.value.fg', 'number-field.bg'],
    ['number-field.value.unit-fg', 'number-field.bg'],
    ['number-field.button.fg', 'number-field.button.bg-default'],
    ['number-field.button.fg', 'number-field.button.bg-hover'],
    ['number-field.button.fg', 'number-field.button.bg-active'],
    ['number-field.border.default', 'number-field.bg', 3],
    // command-palette
    ['command-palette.input.fg', 'command-palette.bg'],
    ['command-palette.input.placeholder', 'command-palette.bg'],
    ['command-palette.group.fg', 'command-palette.bg'],
    ['command-palette.item.fg-default', 'command-palette.bg'],
    ['command-palette.item.fg-default', 'command-palette.item.bg-hover'],
    ['command-palette.item.fg-active', 'command-palette.item.bg-active'],
    ['command-palette.item.fg-meta', 'command-palette.bg'],
    ['command-palette.footer.fg', 'command-palette.footer.bg'],
    // empty-state
    ['empty-state.icon.fg', 'empty-state.icon.bg', 3],
    ['empty-state.title.fg', 'empty-state.bg'],
    ['empty-state.desc.fg', 'empty-state.bg'],
    // breadcrumb
    ['breadcrumb.item.fg-default', 'bg.canvas'],
    ['breadcrumb.item.fg-hover', 'breadcrumb.item.bg-hover'],
    ['breadcrumb.item.fg-current', 'bg.canvas'],
    // kbd
    ['kbd.fg', 'kbd.bg'],
    ['kbd.border', 'kbd.bg', 1.5],
    // code-block
    ['code-block.header.fg', 'code-block.header.bg'],
    ['code-block.body.fg', 'code-block.bg'],
    ['code-block.body.line-number-fg', 'code-block.bg'],
    // textarea
    ['textarea.fg.default', 'textarea.bg.default'],
    ['textarea.fg.placeholder', 'textarea.bg.default'],
    ['textarea.border.default', 'textarea.bg.default', 3],
    // search-field
    ['search-field.fg.default', 'search-field.bg.default'],
    ['search-field.fg.placeholder', 'search-field.bg.default'],
    ['search-field.fg.icon', 'search-field.bg.default', 3],
    // toggle-group
    ['toggle-group.item.fg-default', 'toggle-group.bg'],
    ['toggle-group.item.fg-hover', 'toggle-group.item.bg-hover'],
    ['toggle-group.item.fg-pressed', 'toggle-group.item.bg-pressed'],
    // pagination
    ['pagination.item.fg-default', 'bg.canvas'],
    ['pagination.item.fg-hover', 'pagination.item.bg-hover'],
    ['pagination.item.fg-current', 'pagination.item.bg-current'],
    // drawer
    ['fg.default', 'drawer.bg'],
    ['fg.muted', 'drawer.footer.bg'],
    // alert-dialog
    ['alert-dialog.icon.fg', 'alert-dialog.icon.bg', 3],
    ['alert-dialog.title.fg', 'alert-dialog.bg'],
    ['alert-dialog.desc.fg', 'alert-dialog.bg'],
    // stat-card
    ['stat-card.label.fg', 'stat-card.bg'],
    ['stat-card.value.fg', 'stat-card.bg'],
    ['stat-card.unit.fg', 'stat-card.bg'],
    ['stat-card.delta.positive', 'stat-card.bg'],
    ['stat-card.delta.warning', 'stat-card.bg'],
    ['stat-card.delta.negative', 'stat-card.bg'],
    ['stat-card.delta.neutral', 'stat-card.bg'],
    // timeline
    ['timeline.title.fg', 'bg.canvas'],
    ['timeline.meta.fg', 'bg.canvas'],
    ['timeline.desc.fg', 'bg.canvas'],
    ['timeline.node.bg-active', 'bg.canvas', 3],
  ];
  for (const [fg, bg, min = 4.5] of componentPairs) add(fg, bg, min);
  // badge tones: recessed neutral plate, tone only in text color
  for (const variant of ['neutral', 'success', 'warning', 'danger', 'accent']) {
    add(`badge.fg.${variant}`, `badge.bg.${variant}`, 4.5);
  }
  return pairs;
}
