import { mkdir, writeFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import solidPlugin from '@solidjs/vite-plugin';
import { build } from 'vite';
import { bundleGuard } from '../../../scripts/bundle-guard.mjs';

// Keep the shared Button rules and their transitive token references across
// all themes, contrast and motion preferences. No runtime stylesheets.
const handoffStyles = {
  postcssPlugin: 'carrot-handoff-styles',
  Once(root) {
    root.walkAtRules('keyframes', rule => { rule.remove(); });
    root.walkRules(rule => {
      if (!/[\\/]ui[\\/]src[\\/]styles\.css$/.test(rule.source.input.file)) return;
      const selectors = rule.selectors.filter(s => /^\.cw-btn(?:--primary)?(?:$|:)/.test(s));
      if (selectors.length) rule.selectors = selectors;
      else rule.remove();
    });
    const needed = new Set();
    const definitions = new Map();
    function collect(value) {
      for (const [name] of value.matchAll(/--cw-[\w-]+/g)) needed.add(name);
    }
    root.walkDecls(decl => {
      if (!decl.prop.startsWith('--cw-')) return collect(decl.value);
      if (!definitions.has(decl.prop)) definitions.set(decl.prop, []);
      definitions.get(decl.prop).push(decl);
    });
    for (const name of needed) {
      if (!definitions.has(name)) throw new Error(`Missing handoff token ${name}`);
      for (const decl of definitions.get(name)) collect(decl.value);
    }
    for (const [name, declarations] of definitions) {
      if (!needed.has(name)) for (const decl of declarations) decl.remove();
    }
  },
};

const bundle = await build({
  configFile: false,
  publicDir: false,
  plugins: [solidPlugin(), bundleGuard('handoff')],
  css: { postcss: { plugins: [handoffStyles] } },
  resolve: { dedupe: ['solid-js', '@solidjs/web'] },
  build: {
    write: false,
    target: 'es2022',
    cssTarget: ['chrome120', 'safari16.4'],
    rolldownOptions: {
      input: fileURLToPath(new URL('../src/handoff/main.tsx', import.meta.url)),
    },
  },
});
const script = bundle.output.find(item => item.type === 'chunk');
const style = bundle.output.find(item => item.fileName.endsWith('.css'));
if (bundle.output.length !== 2 || !style || !script || script.imports.length || script.dynamicImports.length
  || /<\/script/i.test(script.code) || /<\/style|@import|url\(/i.test(style.source)
  || !style.source.includes('.cw-btn{') || !style.source.includes('.cw-btn--primary{')) {
  throw new Error('Expected a standalone handoff script and Button stylesheet');
}

const html = `<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="color-scheme" content="light dark">
<title>CarrotPilot</title>
<link rel="icon" href="data:,">
<script id="carrotAssetManifest" type="application/json"></script>
<style>${style.source}</style>
</head>
<body>
<div id="root"></div>
<script type="module">${script.code}</script>
</body>
</html>
`;
const size = Buffer.byteLength(html);
if (size > 60 * 1024) throw new Error('Insufficient space for legacy manifest and bootstrap');
const out = new URL('../dist-handoff/', import.meta.url);
await mkdir(out, { recursive: true });
await writeFile(new URL('index.html', out), html);
console.log(`dist-handoff/index.html (${size} bytes)`);
