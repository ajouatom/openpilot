import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { defineConfig } from 'vite';
import solidPlugin from '@solidjs/vite-plugin';
import { deviceAssetManifest } from './scripts/device-asset-manifest';
import { terminalStyles } from './src/device/terminal/styles-plugin';
import { bundleGuard } from '../../scripts/bundle-guard.mjs';

const here = (path: string) => fileURLToPath(new URL(path, import.meta.url));

export default defineConfig(({ mode }) => {
  if (!['device', 'guest', 'demo'].includes(mode)) throw new Error('Choose --mode demo, device or guest');
  const device = mode !== 'demo';
  const guest = mode === 'guest';
  return {
    root: device ? here('./src/device/') : here('./'),
    base: device ? '/' : './',
    publicDir: device ? false : here('./public/'),
    plugins: [
      mode === 'device' && deviceAssetManifest(),
      device && terminalStyles(),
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
    worker: {
      plugins: () => [{
        name: 'seek-bzip-metadata',
        enforce: 'pre',
        load(id) {
          // The decoder imports its package manifest for these two fields.
          // Exclude unrelated repository links and contributor contact details.
          if (!id.endsWith('/seek-bzip/package.json')) return;
          const { version, license } = JSON.parse(readFileSync(id, 'utf8'));
          return JSON.stringify({ version, license });
        },
      }],
    },
    server: device ? {} : {
      fs: { allow: [here('../../'), here('../../../../../assets/')] },
    },
    resolve: {
      dedupe: ['solid-js', '@solidjs/web'],
      alias: {
        '@': here('./src'),
        '@artwork': here('../../../../../assets'),
        '@onroad': here('../../../../../ui/onroad_native/assets'),
        '@vision': here('../../../../vision/out'),
      },
    },
    build: {
      target: 'es2022',
      outDir: here(guest ? './dist-device/support/' : device ? './dist-device/' : './dist/'),
      emptyOutDir: true,
      rolldownOptions: guest ? { input: here('./src/device/guest.html') } : device ? {
        input: { index: here('./src/device/index.html'), recovery: here('./src/device/recovery.html') },
      } : {
        output: {
          codeSplitting: {
            groups: [{ name: 'settings-catalog', test: /settings-catalog[\\/]generated[\\/]/ }],
          },
        },
      },
    },
  };
});
