#!/usr/bin/env node
// Token gate: DTCG shape/graph/theme parity, WCAG AA contrast matrix, manifest hashes, removed-token baseline.
// Zero dependencies. Run after `node build.mjs`.
import { createHash } from 'node:crypto';
import { readFile, readdir, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import {
  SRC_FILES,
  COMPONENT_DIR,
  RULE_VERSION,
  flattenTokens,
  toVarName,
  parseColorToken,
  hexToRgb,
  validateGraph,
  resolveColorByKey,
  contrastRatio,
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

async function readJson(file) {
  return JSON.parse(await readFile(file, 'utf8'));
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
  const expectedSources = [
    [primSrc, prim.size],
    [darkSrc, semDark.size],
    [lightSrc, semLight.size],
    [highSrc, highDark.size + highLight.size],
  ];
  for (const src of compSrcs) {
    const map = flattenTokens(JSON.parse(src.text));
    expectedSources.push([src, map.size]);
    for (const [key, token] of map) {
      if (comp.has(key)) throw new Error(`Duplicate component token ${key} (in ${src.name})`);
      comp.set(key, token);
    }
  }

  validateGraph(prim, semDark, semLight, comp);
  validateSemanticOverrides(prim, semDark, highDark, 'semantic.high.dark');
  validateSemanticOverrides(prim, semLight, highLight, 'semantic.high.light');

  const variables = new Map();
  for (const key of [...prim.keys(), ...semDark.keys(), ...comp.keys()]) {
    const name = toVarName(key);
    const prior = variables.get(name);
    if (prior && prior !== key) throw new Error(`CSS name collision: ${prior} and ${key} both emit ${name}`);
    variables.set(name, key);
  }
  for (const [key, { value, type }] of prim) {
    if (type !== 'color' || !value.hex) continue;
    const actual = parseColorToken(value);
    const annotated = hexToRgb(value.hex);
    if (['r', 'g', 'b'].some((channel) => Math.abs(actual[channel] - annotated[channel]) > 1)) {
      throw new Error(`Color annotation does not match CSS: ${key}`);
    }
  }

  const pairs = contrastPairs();
  let failures = 0;
  const details = [];
  for (const [theme, sem] of [
    ['dark', semDark],
    ['light', semLight],
    ['dark-high', mergeSemantic(semDark, highDark)],
    ['light-high', mergeSemantic(semLight, highLight)],
  ]) {
    for (const [fgKey, bgKey, min] of pairs) {
      try {
        const fg = resolveColorByKey(prim, sem, comp, fgKey);
        const bg = resolveColorByKey(prim, sem, comp, bgKey);
        const ratio = contrastRatio(fg, bg);
        if (ratio < min) {
          failures++;
          details.push(`FAIL [${theme}] ${fgKey} on ${bgKey}: ${ratio.toFixed(2)} < ${min}`);
        }
      } catch (err) {
        failures++;
        details.push(`ERROR [${theme}] ${fgKey} on ${bgKey}: ${err.message}`);
      }
    }
  }

  // manifest/disk drift check
  const manifest = await readJson(path.join(distDir, 'tokens.manifest.json'));
  if (manifest.ruleVersion !== RULE_VERSION) throw new Error(`manifest ruleVersion ${manifest.ruleVersion} != ${RULE_VERSION} — rebuild`);
  const expectedCounts = {
    primitive: prim.size,
    semantic: semDark.size,
    component: comp.size,
  };
  for (const [layer, count] of Object.entries(expectedCounts)) {
    if (manifest.counts?.[layer] !== count) throw new Error(`manifest counts.${layer} mismatch — run node build.mjs`);
  }
  if (manifest.counts?.componentFiles !== compSrcs.length) throw new Error('manifest counts.componentFiles mismatch — rebuild');
  if (manifest.contrastPairs !== pairs.length) throw new Error('manifest contrastPairs mismatch — rebuild');
  if (manifest.highContrastOverrides?.dark !== highDark.size || manifest.highContrastOverrides?.light !== highLight.size) {
    throw new Error('manifest highContrastOverrides mismatch — rebuild');
  }

  if ((manifest.sources?.length ?? 0) !== expectedSources.length) {
    throw new Error('manifest sources length mismatch — run node build.mjs');
  }
  for (const [{ name, buf }, count] of expectedSources) {
    const file = 'src/' + name;
    const entry = manifest.sources?.find((s) => s.file === file);
    if (!entry) throw new Error(`manifest missing source ${file}`);
    if (entry.tokens !== count) throw new Error(`manifest token count mismatch for ${file} — rebuild`);
    if (entry.sha256 !== sha256(buf) || entry.bytes !== buf.length) throw new Error(`manifest source hash mismatch for ${file} — rebuild`);
  }
  for (const outFile of ['dist/tokens.css', 'dist/tokens.d.ts']) {
    const buf = await readFile(path.join(root, outFile));
    const entry = manifest.outputs?.find((s) => s.file === outFile);
    if (!entry) throw new Error(`manifest missing output ${outFile}`);
    if (entry.sha256 !== sha256(buf) || entry.bytes !== buf.length) throw new Error(`manifest output hash mismatch for ${outFile} — rebuild`);
  }

  // removed/renamed public token gate
  const baseline = await readJson(path.join(root, 'tokens.baseline.json'));
  const publicKeys = [...new Set([...semDark.keys(), ...comp.keys()])].sort();
  const publicSet = new Set(publicKeys);
  const known = new Set(baseline.public);
  if (!known.size || known.size !== baseline.public.length) throw new Error('Invalid or duplicate public token baseline');
  const removed = baseline.public.filter((k) => !publicSet.has(k));
  const added = publicKeys.filter((k) => !known.has(k));
  if (removed.length) {
    failures++;
    details.push(`FAIL removed/renamed public tokens (${removed.length}): ${removed.slice(0, 12).join(', ')}${removed.length > 12 ? ' …' : ''}`);
  }

  if (added.length) {
    if (!failures && process.argv.includes('--accept-additions')) {
      await writeFile(path.join(root, 'tokens.baseline.json'), JSON.stringify({ ...baseline, public: publicKeys }, null, 2) + '\n');
      console.log(`Registered ${added.length} additional public names. No existing names removed.`);
    } else {
      failures++;
      details.push(`FAIL unregistered public tokens (${added.length}): ${added.slice(0, 12).join(', ')}. Review additions before running check.mjs --accept-additions.`);
    }
  }
  if (details.length) {
    console.error(details.join('\n'));
  }
  if (failures > 0) process.exit(1);
  console.log(
    `tokens check ok: contrasts=${pairs.length * 4}, themes=dark/light + high-contrast overrides, publicTokens=${publicKeys.length}, componentFiles=${compSrcs.length}, manifest hashes verified, baseline ok`,
  );
}

main().catch((err) => {
  console.error(err.message ?? err);
  process.exit(1);
});
