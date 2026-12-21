import { relative, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = fileURLToPath(new URL('..', import.meta.url));
const deviceModules = /^(?:packages\/(?:device-entry|protocol)\/|apps\/(?:web|intro)\/src\/device\/)/;
const shared = /^packages\/(?:brand|ui|tokens)\//;

// Examine resolved modules, even if the compiler would discard their exports.
export function checkModule(mode, path) {
  if (mode === 'device') {
    if (shared.test(path) || deviceModules.test(path)) return;
  } else if (mode === 'demo' && !deviceModules.test(path)) {
    return;
  }
  throw new Error('Unexpected ' + mode + ' dependency: ' + path);
}

export function bundleGuard(mode) {
  if (!['device', 'demo'].includes(mode)) throw new Error('Specify demo or device explicitly');
  return {
    name: 'carrot-build-boundary',
    apply: 'build',
    config() {
      // Never expose arbitrary VITE_* variables to a review or device bundle.
      return { envDir: false, envPrefix: [] };
    },
    generateBundle() {
      for (const id of this.getModuleIds()) {
        if (id.startsWith('\0') || id.startsWith('vite:')) continue;
        const path = relative(root, resolve(id.split('?')[0])).split(sep).join('/');
        if (path.startsWith('node_modules/') || path.includes('/node_modules/')) continue;
        checkModule(mode, path);
      }
    },
  };
}
