import { For, Show, createEffect, onCleanup } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { ScrollStrip } from '@/shared/ui/scroll-strip';
import './terminal.css';

const keys = ['esc', 'tab', 'ctrl', 'ctrl_c', 'ctrl_d', 'clear', 'detach', 'home', 'end', 'page_up', 'page_down'] as const;
const clipboard = ['copy', 'paste'] as const;
const arrows = ['left', 'up', 'down', 'right'] as const;
export type TerminalKey = typeof keys[number] | typeof clipboard[number] | typeof arrows[number] | 'enter';
type KeyLabels = Record<'keys' | 'clear' | 'detach' | typeof arrows[number], string>
  & Partial<Record<'arrows' | 'copy' | 'paste', string>>;
const symbols = {
  esc: 'Esc', ctrl: 'Ctrl', ctrl_c: 'Ctrl+C', ctrl_d: 'Ctrl+D', tab: 'Tab', home: 'Home', end: 'End',
  page_up: 'PgUp', page_down: 'PgDn', up: '↑', down: '↓', left: '←', right: '→', enter: '↵',
};

/** Repeats while it is held, as a keyboard does. The first press is the click itself. */
function repeat(press: () => void) {
  let timer: number | undefined;
  let repeated = false;
  const stop = () => {
    clearTimeout(timer);
    timer = undefined;
  };
  const next = () => {
    repeated = true;
    press();
    timer = window.setTimeout(next, 70);
  };
  onCleanup(stop);
  return {
    onPointerDown: (event: PointerEvent) => {
      stop();
      repeated = false;
      if (event.button === 0) timer = window.setTimeout(next, 400);
    },
    onPointerUp: stop, onPointerLeave: stop, onPointerCancel: stop,
    onContextMenu: (event: MouseEvent) => event.preventDefault(),
    onClick: () => {
      if (!repeated) press();
      repeated = false;
    },
  };
}

/** The keys a phone keyboard lacks. Copy, paste, the arrows and Enter always stay in view, the others scroll. */
export function TerminalKeys(props: {
  labels: KeyLabels;
  enter?: string;
  connected: boolean;
  ctrl: boolean;
  onKey: (key: TerminalKey) => void;
}) {
  const Key = (key: { id: TerminalKey; label?: string; children: JSX.Element }) => (
    <button type="button" class="system-terminal__key" data-terminal-key={key.id} disabled={!props.connected && key.id !== 'copy'}
      aria-label={key.label} aria-pressed={key.id === 'ctrl' ? (props.ctrl ? 'true' : 'false') : undefined}
      onMouseDown={event => event.preventDefault()}
      {...((arrows as readonly string[]).includes(key.id) ? repeat(() => props.onKey(key.id)) : { onClick: () => props.onKey(key.id) })}>
      {key.children}
    </button>
  );
  return (
    <div class="system-terminal__keys">
      <ScrollStrip class="system-terminal__more" label={props.labels.keys}>
        <For each={keys}>{id => <Key id={id}>{id === 'clear' || id === 'detach' ? props.labels[id] : symbols[id]}</Key>}</For>
      </ScrollStrip>
      <div class="system-terminal__fixed">
        <For each={clipboard}>{id => <Show when={props.labels[id]}><Key id={id}>{props.labels[id]}</Key></Show>}</For>
        <div class="system-terminal__arrows" role="group" aria-label={props.labels.arrows ?? props.labels.keys}>
          <For each={arrows}>{id => <Key id={id} label={props.labels[id]}>{symbols[id]}</Key>}</For>
          <Show when={props.enter}><Key id="enter" label={props.enter}>{symbols.enter}</Key></Show>
        </div>
      </div>
    </div>
  );
}

export function useTerminalViewport(shown = () => true) {
  createEffect(shown, visible => {
    const view = window.visualViewport;
    if (!visible || !view) return;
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
    return () => {
      view.removeEventListener('resize', fit);
      view.removeEventListener('scroll', fit);
      root.removeProperty('--_terminal-height');
      root.removeProperty('--_terminal-top');
    };
  });
}
