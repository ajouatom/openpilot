#!/usr/bin/env node
// Lightweight architecture + token lint for the Solid apps.
// Checks FSD imports, exports, token use and literal UI copy. Zero dependencies.
import { createHash } from 'node:crypto';
import { toVarName } from '../../../packages/tokens/tokens-core.mjs';
import { existsSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const APP_ROOT = path.resolve(HERE, '..');
const WORKSPACE = path.resolve(APP_ROOT, '../..');
const SRC = path.join(APP_ROOT, 'src');
const UI_SRC = path.join(WORKSPACE, 'packages/ui/src');
const TOKENS_CSS = path.join(WORKSPACE, 'packages/tokens/dist/tokens.css');

const LAYERS = ['app', 'pages', 'widgets', 'features', 'entities', 'shared'];
const layerRank = new Map(LAYERS.map((layer, index) => [layer, index]));

function walk(dir, extensions, out = []) {
  for (const name of readdirSync(dir)) {
    const file = path.join(dir, name);
    const stats = statSync(file);
    if (stats.isDirectory()) walk(file, extensions, out);
    else if (extensions.some((ext) => name.endsWith(ext))) out.push(file);
  }
  return out;
}

const errors = [];
const rel = (file) => path.relative(WORKSPACE, file).replaceAll('\\', '/');
const appModules = walk(SRC, ['.ts', '.tsx']);
const introModules = walk(path.join(WORKSPACE, 'apps/intro/src'), ['.ts', '.tsx']);
const uiModules = walk(UI_SRC, ['.ts', '.tsx']);
const modules = new Map([...appModules, ...introModules, ...uiModules].map((file) => [file, readFileSync(file, 'utf8')]));

function layerOf(specifier) {
  if (!specifier.startsWith('@/')) return null;
  const rest = specifier.slice(2).split('/');
  const layer = rest[0];
  const slice = rest[1] ?? '';
  return layerRank.has(layer) ? { layer, slice, specifier } : null;
}

// The device entry may only share pure public exports, never demo stores.
const presentationEntries = new Set([
  '@/entities/logs/presentation', '@/entities/web-settings/layout', '@/features/configure-drive-layout/presentation',
  '@/widgets/drive-workspace/ReplayHudView', '@/widgets/drive-workspace/cluster-hud',
  '@/entities/terminal/options', '@/widgets/terminal/presentation',
  '@/widgets/drive-workspace/presentation', '@/widgets/drive-workspace/tools', '@/widgets/drive-workspace/insights',
]);

// 1) FSD import boundaries + explicit exports in app source.
for (const file of appModules) {
  const text = modules.get(file);
  const directory = path.relative(SRC, file).split(path.sep)[0];
  const fileLayer = ['device', 'handoff'].includes(directory) ? 'app' : directory;
  if (!layerRank.has(fileLayer)) {
    if (fileLayer === 'main.tsx') continue; // bootstrap entry point
    errors.push(`${rel(file)}: file is outside FSD layers`);
    continue;
  }
  if (/^\s*export\s+\*\s/m.test(text)) {
    errors.push(`${rel(file)}: wildcard re-export (export *) is forbidden`);
  }
  const specifiers = [
    ...text.matchAll(/(?:from|import)\s+['"]([^'"]+)['"]/g),
  ].map((match) => match[1]);
  for (const specifier of specifiers) {
    if (specifier.startsWith('@carrot/ui/') && !['@carrot/ui/styles.css', '@carrot/ui/meta'].includes(specifier)) {
      errors.push(`${rel(file)}: deep @carrot/ui import (${specifier}); use a public export`);
    }
    const target = layerOf(specifier);
    if (!target) continue;
    // Shared library/UI items can have their own public index.
    const segments = specifier.slice(2).split('/');
    const sharedItem = target.layer === 'shared' && ['lib', 'ui'].includes(target.slice);
    const presentation = presentationEntries.has(specifier);
    if ((!presentation && segments.length !== 2 && !(sharedItem && segments.length === 3)) || segments.some((part) => !/^[\w-]+$/.test(part))) {
      errors.push(`${rel(file)}: deep import (${specifier}); import the slice index instead`);
      continue;
    }
    const entry = path.join(SRC, ...segments);
    if (target.layer !== 'app' && !(presentation ? ['.ts', '.tsx'].some(ext => existsSync(entry + ext)) : existsSync(path.join(entry, 'index.ts')))) {
      errors.push(`${rel(file)}: ${specifier} has no slice index.ts public API`);
    }
    const currentRank = layerRank.get(fileLayer);
    const targetRank = layerRank.get(target.layer);
    if (targetRank < currentRank) {
      errors.push(`${rel(file)}: ${fileLayer} must not import ${target.layer} (${specifier})`);
    } else if (targetRank === currentRank && target.layer !== 'app') {
      const currentSlice = path.relative(SRC, file).split(path.sep)[1] ?? '';
      if (target.slice !== currentSlice) {
        errors.push(`${rel(file)}: cross-slice import inside ${fileLayer} (${specifier})`);
      }
    }
  }
}

for (const file of introModules) {
  const text = modules.get(file);
  if (/^\s*export\s+\*/m.test(text)) errors.push(`${rel(file)}: use explicit named exports`);
  for (const [, specifier] of text.matchAll(/(?:from|import)\s+['"](@carrot\/ui\/[^'"]+)['"]/g)) {
    if (!['@carrot/ui/styles.css', '@carrot/ui/meta'].includes(specifier)) {
      errors.push(`${rel(file)}: deep @carrot/ui import (${specifier})`);
    }
  }
}

// 2) @carrot/ui is domain-agnostic and uses explicit exports.
for (const file of uiModules) {
  const text = modules.get(file);
  if (/^\s*export\s+\*\s/m.test(text)) {
    errors.push(`${rel(file)}: wildcard re-export (export *) is forbidden`);
  }
  const specifiers = [...text.matchAll(/(?:from|import)\s+['"]([^'"]+)['"]/g)].map((match) => match[1]);
  for (const specifier of specifiers) {
    if (specifier.startsWith('@/') || specifier.startsWith('@carrot/tokens') || specifier.startsWith('@carrot/web')) {
      errors.push(`${rel(file)}: @carrot/ui must stay domain-agnostic (${specifier})`);
    }
  }
}

// 3) Check authored CSS only. Generated gallery bundles already include UI styles.
const tokensText = readFileSync(TOKENS_CSS, 'utf8');
const definedTokens = new Set([...tokensText.matchAll(/(--cw-[\w-]+)\s*:/g)].map((match) => match[1]));
const baseline = JSON.parse(readFileSync(path.join(WORKSPACE, 'packages/tokens/tokens.baseline.json'), 'utf8'));
const publicTokens = new Set(baseline.public.map(toVarName));
const cssFiles = [
  SRC, UI_SRC, path.join(WORKSPACE, 'apps/intro/src'), path.join(WORKSPACE, 'apps/gallery/assets'),
].flatMap((dir) => walk(dir, ['.css']));
for (const file of cssFiles) {
  const text = readFileSync(file, 'utf8').replace(/\/\*[\s\S]*?\*\//g, '');
  checkStyles(file, text);
  if (file.startsWith(UI_SRC) && /(?:\.app-(?:topbar|rail|bottomnav)\b|#main-content|data-route-transition)/.test(text)) {
    errors.push(rel(file) + ': app shell rules belong to the app');
  }
}

function checkStyles(file, text, refs = []) {
  const report = (label, hits) => {
    if (hits.length) errors.push(rel(file) + ': ' + label + ': ' + [...new Set(hits)].slice(0, 6).join(', '));
  };
  report('raw color', text.match(/(?<!url\()#[\da-f]{3,8}\b|\b(?:rgba?|hsla?|hwb|(?:ok)?lch|(?:ok)?lab|color)\(/gi) || []);
  report('remote CSS resource', text.match(/(?:@import\s+|url\(\s*)['"]?(?:https?:)?\/\/[^\s)'"]+/gi) || []);
  for (const [, name] of text.matchAll(/var\(\s*(--cw-[\w-]+)/g)) refs.push(name);
  // Geometry (breakpoints, tracks, hairlines) and zero-duration visibility
  // transitions are structural. Restrict checks to design properties.
  const raw = [];
  for (const [, property, value] of text.matchAll(/(?:^|[;{])\s*([\w-]+)\s*:\s*([^;{}]+)/gm)) {
    const css = value.trim();
    if (property.startsWith('--cw-')) refs.push(property); // scoped token overrides
    if (/^(?:font|font-size|border(?:-[\w-]+)?-radius|box-shadow|text-shadow)$/.test(property)
        && /(?:^|[\s,(])[-.\d]+(?:px|r?em|pt)\b/.test(css)) raw.push(property + ': ' + css);
    if (property === 'font-weight' && /^\d/.test(css)) raw.push(property + ': ' + css);
    const spacing = /^(?:(?:column-|row-)?gap|(?:margin|padding)(?:-[\w-]+)?)$/.test(property);
    const tracking = property === 'letter-spacing' && /-?[\d.]+(?:px|r?em)\b/.test(css);
    const leading = property === 'line-height' && /^1\.\d+$/.test(css);
    if (tracking || leading || (spacing && /(?<![\w.-])(?:[2-9]|\d{2,})px\b/.test(css))) {
      raw.push(property + ': ' + css);
    }
    if (/^(?:animation|transition)(?:-timing-function)?$/.test(property) && /\bcubic-bezier\(/i.test(css)) {
      raw.push(property + ': ' + css);
    }
    if (/^(?:animation|transition)(?:-duration|-delay)?$/.test(property)
        && !(property.endsWith('-duration') && /^0\.01ms\s*!important$/i.test(css))
        && [...css.matchAll(/(?:^|[\s,(])-?([\d.]+)(?:ms|s)\b/g)].some(([, amount]) => Number(amount) > 0)) {
      raw.push(property + ': ' + css);
    }
  }
  report('unknown token', refs.filter((name) => !definedTokens.has(name)));
  report('primitive-only token', refs.filter((name) => definedTokens.has(name) && !publicTokens.has(name)));
  report('raw design value', raw);
}

// TS consumers also read custom properties directly and set SVG paint in JSX.
// Only inspect literal declarations. Measured positions and progress stay dynamic.
for (const [file, source] of modules) {
  const text = source.replace(/\/\*[\s\S]*?\*\/|^\s*\/\/.*$/gm, '');
  const refs = [...text.matchAll(/(?:var\(\s*|['"])(--cw-[\w-]+)(?=['",)\s])/g)].map((m) => m[1]);
  const styles = [];
  const declaration = (prop, value) => {
    const name = prop.startsWith('--') ? prop : prop.replace(/[A-Z]/g, (c) => '-' + c.toLowerCase());
    styles.push(name + ':' + value);
  };
  for (const [, prop, , value] of text.matchAll(/(?:\.style\.(\w+)|\b(?:style|fill|stroke|stop-color))\s*=\s*\{?\s*(["'])([^\n]*?)\2/g)) {
    if (prop) declaration(prop, value);
    else styles.push(value);
  }
  for (const [, prop, , value] of text.matchAll(/\.style\.setProperty\(\s*["']([\w-]+)["']\s*,\s*(["'])(.*?)\2/g)) {
    declaration(prop, value);
  }
  for (const [, object] of text.matchAll(/\bstyle\s*=\s*\{\s*\{((?:[^{}]|\$\{[^{}]*\})*)\}/g)) {
    for (const [, prop, , value] of object.matchAll(/['"]?([\w-]+)['"]?\s*:\s*(["'])(.*?)\2/g)) {
      declaration(prop, value);
    }
  }
  if (styles.length || refs.length) checkStyles(file, styles.join(';'), refs);
  if (!file.endsWith('.tsx')) continue;
  // Target CJK and multi-word prose, not isolated units, keys or message IDs.
  const copy = /[\p{Script=Hangul}\p{Script=Han}]|[a-z]{2,}\s+[a-z]{2,}/u;
  const literal = /(?:\s(?:aria-label|aria-description|aria-valuetext|ariaLabel|title|placeholder|alt|label|description|message)=\{?\s*|>\s*\{\s*)(["'])([^"'\n{}]+)\1|>([^<>{}]+)<\//g;
  for (const match of text.matchAll(literal)) {
    const value = (match[2] ?? match[3]).trim();
    if (copy.test(value)) errors.push(rel(file) + ': localize JSX text: ' + value.slice(0, 80));
  }
}

// 4) Every UI component module should declare a meta block (lightweight check).
for (const file of uiModules) {
  if (!file.endsWith('.tsx')) continue;
  const base = path.basename(file);
  if (base === 'icons.tsx' || base === 'index.tsx') continue;
  const text = modules.get(file);
  if (text.includes('export function ') && !/export const \w+Meta\s*=/.test(text)) {
    errors.push(`${rel(file)}: component module is missing an exported *Meta descriptor`);
  }
}

// 5) The generated fixture must carry its real source provenance.
const fixtureFile = path.join(SRC, 'entities/settings-catalog/generated/settings-catalog.json');
const fixture = JSON.parse(readFileSync(fixtureFile, 'utf8'));
if (!fixture?.source?.sha256 || !fixture?.source?.file) {
  errors.push(`${rel(fixtureFile)}: missing source provenance`);
}
const items = new Map(fixture.items.map((item) => [item.name, item]));
const totalItems = fixture.items.length;
const visible = (item) => item && !item.searchOnly && !item.detailParent;
const visibleItems = fixture.items.filter(visible).length;
if (!fixture.categories.length || !totalItems || items.size !== totalItems || !visibleItems) {
  errors.push('Settings catalog is empty or has duplicate keys');
}
const referenced = new Set();
for (const { groups } of fixture.categories) {
  for (const group of groups) {
    const names = group.sections.flatMap((section) => section.items);
    for (const name of names) {
      if (!items.has(name)) errors.push('Unknown menu setting ' + name);
      referenced.add(name);
    }
    if (names.filter((name) => visible(items.get(name))).length !== group.count) {
      errors.push('Stale visible count for ' + group.id);
    }
  }
}
for (const item of fixture.items) {
  if (visible(item) && !referenced.has(item.name)) errors.push('Missing visible setting ' + item.name);
  if (item.detailParent && !items.has(item.detailParent)) errors.push('Unknown parent of ' + item.name);
}

// Review source and normalized payload changes independently of line endings.
const fixtureBaseline = path.join(HERE, 'settings-catalog.baseline.json');
const fingerprint = {
  source: fixture.source.file,
  sourceSha256: fixture.source.sha256,
  catalogSha256: createHash('sha256').update(JSON.stringify([fixture.categories, fixture.items])).digest('hex'),
};
if (!errors.length && process.argv.includes('--accept-catalog')) {
  writeFileSync(fixtureBaseline, JSON.stringify(fingerprint, null, 2) + '\n');
} else if (!existsSync(fixtureBaseline) ||
           JSON.stringify(JSON.parse(readFileSync(fixtureBaseline, 'utf8'))) !== JSON.stringify(fingerprint)) {
  errors.push('Settings catalog changed. Review the fixture, then run check-boundaries.mjs --accept-catalog.');
}

if (errors.length) {
  console.error(`boundary/token check failed (${errors.length})`);
  for (const error of errors) console.error(`  - ${error}`);
  process.exit(1);
}
console.log(
  `boundary/token check ok: ${appModules.length} app modules, ${introModules.length} intro modules, ` +
    `${uiModules.length} ui modules, ${cssFiles.length} css files, ` +
    `fixture ${fixture.categories.length} categories/${totalItems} params (${visibleItems} visible)`,
);
