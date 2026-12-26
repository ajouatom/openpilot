import { runnerImport } from 'vite';
import solid from '@solidjs/vite-plugin';

// Load the same TSX as the browser through the public workspace entry points.
const { module: { examples, UI_COMPONENT_META, ui } } = await runnerImport('./examples.tsx', {
  configFile: false,
  plugins: [solid()],
  resolve: { dedupe: ['solid-js', '@solidjs/web'] },
});

const publicNames = new Set(Object.entries(ui)
  .filter(([key]) => key.endsWith('Meta'))
  .map(([, meta]) => meta.name));
const names = new Set();
const slugs = new Set();
for (const { slug, name, status, summary, tokens } of UI_COMPONENT_META) {
  if (!/^[a-z][a-z0-9-]*$/.test(slug) || slugs.has(slug) || names.has(name) ||
      typeof ui[name] !== 'function' || !publicNames.has(name) ||
      !['alpha', 'ready', 'deprecated'].includes(status) || !summary.trim() || !tokens.length ||
      typeof examples[name]?.render !== 'function' || !examples[name].api.trim()) {
    throw new Error('Invalid or duplicate UI metadata or missing live example: ' + name);
  }
  slugs.add(slug);
  names.add(name);
}
for (const key of [...Object.keys(examples), ...publicNames]) {
  if (!names.has(key)) throw new Error('Missing UI metadata for ' + key);
}
if (!names.size) throw new Error('Empty UI gallery');
console.log('Gallery matched ' + names.size + ' public UI components to their live examples.');
