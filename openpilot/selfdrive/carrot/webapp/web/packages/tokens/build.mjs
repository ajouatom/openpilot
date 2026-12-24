#!/usr/bin/env node
// Token compiler (zero dependencies).
// DTCG 2025.10 structured sources -> dist/tokens.css, dist/tokens.d.ts, dist/tokens.manifest.json
// Component tokens are split per component under src/components/*.tokens.json.
import { createHash } from 'node:crypto';
import { mkdir, readFile, readdir, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import {
  SRC_FILES,
  COMPONENT_DIR,
  RULE_VERSION,
  flattenTokens,
  validateGraph,
  resolvePrimitive,
  resolveSemantic,
  formatCssValue,
  formatComponentCss,
  toVarName,
  contrastPairs,
  mergeSemantic,
  validateSemanticOverrides,
} from './tokens-core.mjs';

const root = path.dirname(fileURLToPath(import.meta.url));
const srcDir = path.join(root, 'src');
const distDir = path.join(root, 'dist');
const sha256 = (data) => createHash('sha256').update(data).digest('hex');

async function readSource(relName) {
  const buf = await readFile(path.join(srcDir, relName));
  return { name: relName, buf, text: buf.toString('utf8') };
}

function blockFor(map, formatter) {
  return [...map.keys()].map((key) => `  ${toVarName(key)}: ${formatter(key)};`).join('\n');
}

async function main() {
  const [primSrc, darkSrc, lightSrc, highSrc] = await Promise.all([
    readSource(SRC_FILES.primitive),
    readSource(SRC_FILES.dark),
    readSource(SRC_FILES.light),
    readSource(SRC_FILES.high),
  ]);

  const compDir = path.join(srcDir, COMPONENT_DIR);
  const compNames = (await readdir(compDir)).filter((name) => name.endsWith('.tokens.json')).sort();
  if (compNames.length === 0) throw new Error(`No component token files in ${COMPONENT_DIR}/`);
  const compSrcs = await Promise.all(compNames.map((name) => readSource(`${COMPONENT_DIR}/${name}`)));

  const prim = flattenTokens(JSON.parse(primSrc.text));
  const semDark = flattenTokens(JSON.parse(darkSrc.text));
  const semLight = flattenTokens(JSON.parse(lightSrc.text));
  const highRaw = JSON.parse(highSrc.text);
  const highDark = flattenTokens(highRaw.dark ?? {});
  const highLight = flattenTokens(highRaw.light ?? {});
  const comp = new Map();
  const compSourceInfo = [];
  for (const src of compSrcs) {
    const map = flattenTokens(JSON.parse(src.text));
    for (const [key, token] of map) {
      if (comp.has(key)) throw new Error(`Duplicate component token ${key} (in ${src.name})`);
      comp.set(key, token);
    }
    compSourceInfo.push({ src, count: map.size });
  }

  validateGraph(prim, semDark, semLight, comp);
  validateSemanticOverrides(prim, semDark, highDark, 'semantic.high.dark');
  validateSemanticOverrides(prim, semLight, highLight, 'semantic.high.light');

  const semDarkHigh = mergeSemantic(semDark, highDark);
  const semLightHigh = mergeSemantic(semLight, highLight);
  const primitiveLines = blockFor(prim, (key) => formatCssValue(resolvePrimitive(prim, key)));
  // Optimisation: emit theme-invariant semantic tokens once in :root instead of duplicating them per theme.
  const darkFormatted = new Map();
  const lightFormatted = new Map();
  for (const key of semDark.keys()) darkFormatted.set(key, formatCssValue(resolveSemantic(prim, semDark, key)));
  for (const key of semLight.keys()) lightFormatted.set(key, formatCssValue(resolveSemantic(prim, semLight, key)));
  const sharedKeys = [...semDark.keys()].filter((key) => lightFormatted.has(key) && darkFormatted.get(key) === lightFormatted.get(key));
  const sharedSet = new Set(sharedKeys);
  const darkOnlyKeys = [...semDark.keys()].filter((key) => !sharedSet.has(key));
  const lightOnlyKeys = [...semLight.keys()].filter((key) => !sharedSet.has(key));
  const listLines = (keys, formatter) => keys.map((key) => `  ${toVarName(key)}: ${formatter(key)};`).join('\n');
  // Skip shared semantic aliases whose CSS custom property name and value are already emitted by the primitive root block.
  const primitiveFormatted = new Map();
  for (const key of prim.keys()) primitiveFormatted.set(toVarName(key), formatCssValue(resolvePrimitive(prim, key)));
  const sharedEmitKeys = sharedKeys.filter((key) => primitiveFormatted.get(toVarName(key)) !== darkFormatted.get(key));
  const semanticSharedLines = listLines(sharedEmitKeys, (key) => darkFormatted.get(key));
  const semanticDarkLines = listLines(darkOnlyKeys, (key) => darkFormatted.get(key));
  const semanticLightLines = listLines(lightOnlyKeys, (key) => lightFormatted.get(key));
  const highDarkLines = [...highDark.keys()].map((key) => `  ${toVarName(key)}: ${formatCssValue(resolveSemantic(prim, semDarkHigh, key))};`).join('\n');
  const highLightLines = [...highLight.keys()].map((key) => `  ${toVarName(key)}: ${formatCssValue(resolveSemantic(prim, semLightHigh, key))};`).join('\n');
  const indentBlock = (text, spaces) => text.split('\n').map((line) => (line ? ' '.repeat(spaces) + line : line)).join('\n');
  const componentLines = blockFor(comp, (key) => formatComponentCss(comp, key));

  const motionKeys = [...semDark.keys()].filter((key) => key.startsWith('motion.duration.'));

  const css = `/* @generated by packages/tokens/build.mjs — do not edit by hand (rule ${RULE_VERSION}) */
@layer cw.tokens {
:root {
${primitiveLines}
}

/* semantic tokens shared by both themes (non-color scales, fixed stage/HUD values) */
:root {
${semanticSharedLines}
}

/* semantic (theme) */
:root,
[data-theme="dark"] {
  color-scheme: dark;
${semanticDarkLines}
}

[data-theme="light"] {
  color-scheme: light;
${semanticLightLines}
}

/* high contrast: manual opt-in ([data-contrast="high"]) or OS preference (opt out with data-contrast="normal") */
:root[data-contrast="high"],
[data-theme="dark"][data-contrast="high"] {
${highDarkLines}
}

[data-theme="light"][data-contrast="high"] {
${highLightLines}
}

@media (prefers-contrast: more) {
  :root:not([data-contrast="normal"]),
  [data-theme="dark"]:not([data-contrast="normal"]) {
${indentBlock(highDarkLines, 4)}
  }

  [data-theme="light"]:not([data-contrast="normal"]) {
${indentBlock(highLightLines, 4)}
  }
}

/* component tokens: always alias semantic/component vars so themes switch automatically */
:root {
${componentLines}
}

@media (prefers-reduced-motion: reduce) {
  :root,
  [data-theme="dark"],
  [data-theme="light"] {
${motionKeys.map((key) => `    ${toVarName(key)}: 0ms;`).join('\n')}
    --cw-motion-scale-press: 1;
  }
}
}
`;

  const allVarNames = [...prim.keys(), ...semDark.keys(), ...comp.keys()].map(toVarName).sort();
  const typeBlock = (name, keys) =>
    `export type ${name} =\n${keys.map((name) => `  | '${name}'`).join('\n') || '  never'};\n`;

  const dts = `/* @generated by packages/tokens/build.mjs — do not edit by hand (rule ${RULE_VERSION}) */
${typeBlock('CwPrimitiveTokenName', [...prim.keys()].map(toVarName).sort())}
${typeBlock('CwSemanticTokenName', [...semDark.keys()].map(toVarName).sort())}
${typeBlock('CwComponentTokenName', [...comp.keys()].map(toVarName).sort())}
${typeBlock('CwTokenName', allVarNames)}
`;

  await mkdir(distDir, { recursive: true });
  await writeFile(path.join(distDir, 'tokens.css'), css, 'utf8');
  await writeFile(path.join(distDir, 'tokens.d.ts'), dts, 'utf8');

  const outputs = [];
  for (const [file, content] of [
    ['dist/tokens.css', css],
    ['dist/tokens.d.ts', dts],
  ]) {
    const buf = Buffer.from(content, 'utf8');
    outputs.push({ file, bytes: buf.length, sha256: sha256(buf) });
  }
  const sources = [
    ...[primSrc, darkSrc, lightSrc].map((src) => ({ src, count: src.name === primSrc.name ? prim.size : semDark.size })),
    { src: highSrc, count: highDark.size + highLight.size },
    ...compSourceInfo.map(({ src, count }) => ({ src, count })),
  ].map(({ src, count }) => ({
    file: `src/${src.name}`,
    bytes: src.buf.length,
    sha256: sha256(src.buf),
    tokens: count,
  }));

  const manifest = {
    schema: 1,
    generatedBy: 'packages/tokens/build.mjs',
    ruleVersion: RULE_VERSION,
    themes: ['dark', 'light'],
    contrastThemes: ['high'],
    counts: {
      primitive: prim.size,
      semantic: semDark.size,
      component: comp.size,
      componentFiles: compNames.length,
    },
    highContrastOverrides: { dark: highDark.size, light: highLight.size },
    contrastPairs: contrastPairs().length,
    sources,
    outputs,
  };

  await writeFile(path.join(distDir, 'tokens.manifest.json'), `${JSON.stringify(manifest, null, 2)}\n`, 'utf8');

  console.log(
    `tokens: primitive=${manifest.counts.primitive} semantic=${manifest.counts.semantic}(x2 themes) component=${manifest.counts.component}(${compNames.length} files) rule=${RULE_VERSION}`,
  );
}

main().catch((err) => {
  console.error(err.message ?? err);
  process.exit(1);
});
