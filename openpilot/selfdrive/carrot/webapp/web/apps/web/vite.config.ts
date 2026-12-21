import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import solidPlugin from '@solidjs/vite-plugin';
import { bundleGuard } from '../../scripts/bundle-guard.mjs';

const here = (path: string) => fileURLToPath(new URL(path, import.meta.url));

export default defineConfig(({ mode }) => {
  if (mode !== 'device' && mode !== 'demo') throw new Error('Choose --mode demo or --mode device');
  const device = mode === 'device';
  return {
    root: device ? here('./src/device/') : here('./'),
    base: device ? '/' : './',
    publicDir: device ? false : here('./public/'),
    plugins: [
      solidPlugin(),
      !device && {
        name: 'carrot-prepaint',
        transformIndexHtml(html) {
          const script = readFileSync(here('./prepaint.js'), 'utf8');
          return html.replace('<!-- prepaint -->', () => '<script>' + script + '</script>');
        },
      },
      bundleGuard(mode),
    ],
    server: device ? {} : {
      fs: { allow: [here('../../'), here('../../../../../assets/')] },
    },
    resolve: {
      dedupe: ['solid-js', '@solidjs/web'],
      alias: {
        '@': here('./src'),
        ...(!device && { '@artwork': here('../../../../../assets') }),
      },
    },
    build: {
      target: 'es2022',
      outDir: here(device ? './dist-device/' : './dist/'),
      emptyOutDir: true,
      rolldownOptions: device ? {} : {
        output: {
          codeSplitting: {
            groups: [{ name: 'settings-catalog', test: /settings-catalog[\\/]generated[\\/]/ }],
          },
        },
      },
    },
  };
});
