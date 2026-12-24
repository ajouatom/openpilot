import type { Plugin } from 'vite';

// xterm 6.0's DOM renderer writes inline style tags and RGB cell attributes.
// documentOverride misses the scrollbar and row factory. Keep the adaptation
// local to the pinned ESM module and fail the build if its writers change.
export function terminalStyles(): Plugin {
  return {
    name: 'carrot-terminal-styles',
    enforce: 'pre',
    config: () => ({ optimizeDeps: { exclude: ['@xterm/xterm'] } }),
    transform(code, id) {
      if (!id.endsWith('/@xterm/xterm/lib/xterm.mjs')) return;
      const tags = /(?:this\._document|\w+\.mainDocument)\.createElement\("style"\)/g;
      const cell = 't.setAttribute("style",`${t.getAttribute("style")||""}${e};`)';
      if (code.match(tags)?.length !== 3 || code.split(cell).length !== 2) {
        this.error('Review xterm DOM styles before upgrading the terminal.');
      }
      return "import { rendererStyle } from '@/device/terminal/renderer-style';\n"
        + code.replace(tags, 'rendererStyle()').replace(cell, 't.style.cssText+=`;${e}`');
    },
  };
}
