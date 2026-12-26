import { For, onCleanup, onSettled } from 'solid-js';
import { ScrollStrip } from '@/shared/ui/scroll-strip';
import './terminal.css';

const keys = ['esc', 'ctrl', 'ctrl_c', 'ctrl_d', 'clear', 'detach', 'tab', 'home', 'end', 'page_up', 'page_down',
  'up', 'down', 'left', 'right'] as const;
export type TerminalKey = typeof keys[number] | 'enter';
type KeyLabels = Record<'keys' | 'clear' | 'detach' | 'up' | 'down' | 'left' | 'right', string>;
const symbols = {
  esc: 'Esc', ctrl: 'Ctrl', ctrl_c: 'Ctrl+C', ctrl_d: 'Ctrl+D', tab: 'Tab', home: 'Home', end: 'End',
  page_up: 'PgUp', page_down: 'PgDn', up: '↑', down: '↓', left: '←', right: '→', enter: '↵',
};

export function TerminalKeys(props: {
  labels: KeyLabels;
  enter?: string;
  connected: boolean;
  ctrl: boolean;
  onKey: (key: TerminalKey) => void;
}) {
  const names = (): readonly TerminalKey[] => props.enter ? [...keys, 'enter'] : keys;
  return (
    <ScrollStrip class="system-terminal__keys" label={props.labels.keys}>
      <For each={names()}>{id =>
        <button type="button" class="system-terminal__key" data-terminal-key={id} disabled={!props.connected}
          aria-label={id === 'enter' ? props.enter : id === 'up' || id === 'down' || id === 'left' || id === 'right' ? props.labels[id] : undefined}
          aria-pressed={id === 'ctrl' ? (props.ctrl ? 'true' : 'false') : undefined}
          onMouseDown={event => event.preventDefault()} onClick={() => props.onKey(id)}>
          {id === 'clear' || id === 'detach' ? props.labels[id] : symbols[id]}
        </button>
      }</For>
    </ScrollStrip>
  );
}

export function useTerminalViewport() {
  onSettled(() => {
    const view = window.visualViewport;
    if (!view) return;
    const root = document.documentElement.style;
    const fit = () => {
      // Do not reflow the terminal when the user zooms in to read output.
      if (view.scale !== 1) return;
      root.setProperty('--_terminal-height', view.height + 'px');
      root.setProperty('--_terminal-top', view.offsetTop + 'px');
    };
    fit();
    view.addEventListener('resize', fit);
    view.addEventListener('scroll', fit);
    onCleanup(() => {
      view.removeEventListener('resize', fit);
      view.removeEventListener('scroll', fit);
      root.removeProperty('--_terminal-height');
      root.removeProperty('--_terminal-top');
    });
  });
}
