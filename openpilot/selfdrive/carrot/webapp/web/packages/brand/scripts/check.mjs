#!/usr/bin/env node
// Consistency checks for brand.config.json → bundled assets and runtime.
// Usage: node scripts/check.mjs
import { readFile } from 'node:fs/promises';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const pkg = path.resolve(here, '..');
const read = (rel) => readFile(path.join(pkg, rel), 'utf8');

const config = JSON.parse(await read('brand.config.json'));
const errors = [];
const expect = (condition, message) => {
  if (!condition) errors.push(message);
};

const top = config.defaults.top;
const bottom = config.defaults.bottom;
const title = `${top[0]}${top.slice(1).toLowerCase()} ${bottom[0]}${bottom.slice(1).toLowerCase()}`;

expect(config.version >= 1, 'config.version missing');
expect(/^[A-Z0-9]+$/.test(top) && /^[A-Z0-9]+$/.test(bottom), 'defaults must be uppercase A–Z/0–9');
expect(
  config.presets.some((preset) => preset.top === top && preset.bottom === bottom),
  'presets must include the default pair',
);
expect(config.presets[0]?.top === top && config.presets[0]?.bottom === bottom, 'first preset must be the default pair');
for (const key of ['top', 'bottom']) {
  const label = config.label[key];
  expect(label.maxSize > label.minSize, `${key}.maxSize must exceed minSize`);
  expect(label.fitRatio > 0 && label.fitRatio <= 1, `${key}.fitRatio must be in (0, 1]`);
  expect(label.trackingMax > 0 && label.trackingMax < 0.3, `${key}.trackingMax looks wrong`);
  expect(label.tracking >= 0 && label.tracking < label.maxSize * 0.2, `${key}.tracking looks wrong`);
  expect(label.stroke > 0, `${key}.stroke must be positive`);
  const arc = label.arc;
  expect(arc.r > 0 && arc.startAngle !== arc.endAngle, `${key}.arc looks wrong`);
}

const template = await read('assets/badge/carrot-badge-template.svg');
expect(template.includes(`data-default-top="${top}"`), 'template data-default-top is stale');
expect(template.includes(`data-default-bottom="${bottom}"`), 'template data-default-bottom is stale');
expect(template.includes(`>${top}</textPath>`), 'template top label is stale');
expect(template.includes(`>${bottom}</textPath>`), 'template bottom label is stale');
expect(template.includes(`${title} badge`), 'template title is stale');
for (const key of ['top', 'bottom']) {
  const label = config.label[key];
  expect(template.includes(`font-size: ${label.maxSize}px; letter-spacing: ${label.tracking}px;`), `template .badge-label-${key} CSS is stale`);
  expect(template.includes(`stroke-width: ${label.stroke};`), `template .badge-label-${key} stroke is stale`);
  expect(template.includes(`data-max-size="${label.maxSize}"`), `template data-max-size (${key}) is stale`);
  expect(template.includes(`data-fit-ratio="${label.fitRatio}"`), `template data-fit-ratio (${key}) is stale`);
  expect(template.includes(`data-tracking-max="${label.trackingMax}"`), `template data-tracking-max (${key}) is stale`);
  expect(template.includes(`data-stroke="${label.stroke}"`), `template data-stroke (${key}) is stale`);
}

const pilotBadge = await read('assets/badge/carrot-pilot-badge.svg');
expect(pilotBadge.includes(`data-brand-config-version="${config.version}"`), 'pilot badge config version is stale');
expect(pilotBadge.includes(`>${title}</title>`), 'pilot badge title is stale');
expect(pilotBadge.includes(`arched ${top} and ${bottom} lettering`), 'pilot badge description is stale');
expect(pilotBadge.includes(`stroke-width="${config.label.top.stroke}"`), 'pilot badge top stroke is stale');
expect(pilotBadge.includes(`stroke-width="${config.label.bottom.stroke}"`), 'pilot badge bottom stroke is stale');

for (const file of ['assets/lockup/carrot-lockup-ink.svg', 'assets/lockup/carrot-lockup-paper.svg']) {
  const lockup = await read(file);
  expect(lockup.includes(`data-brand-config-version="${config.version}"`), `${file} config version is stale`);
  expect(lockup.includes(`>${title}</title>`), `${file} title is stale`);
  expect(lockup.includes(`${top} in bold, ${bottom} below`), `${file} description is stale`);
}

for (const [stylesheet, license] of [
  ['fonts.css', 'fonts/OFL.txt'],
  ['badge-font.css', 'fonts/LuckiestGuy-LICENSE.txt'],
]) {
  const css = await read(stylesheet);
  const font = css.match(/url\('\.\/(fonts\/[\w.-]+\.woff2)'\)/)?.[1];
  expect(font && (await readFile(path.join(pkg, font))).toString('ascii', 0, 4) === 'wOF2', stylesheet + ' needs a local WOFF2 font');
  expect((await read(license)).trim(), license + ' is empty');
}

const runtime = await read('badge.mjs');
expect(!/DEFAULTS|['"]CARROT['"]|['"]PILOT['"]/.test(runtime), 'badge.mjs must not hardcode label defaults');

if (errors.length) {
  console.error(`brand check failed (${errors.length}):`);
  for (const error of errors) console.error(`- ${error}`);
  process.exit(1);
}
console.log(`brand check ok: defaults=${top}/${bottom}, presets=${config.presets.length}, template/pilot/lockups/fonts/runtime aligned`);
