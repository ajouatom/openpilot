import type { TerminalControl, TerminalEvent } from '@carrot/protocol';

type Dimensions = { cols: number; rows: number };
type Handlers = {
  ready(): void;
  resized(cols: number, rows: number): void;
  moved(path: string): void;
  output(data: Uint8Array): void;
  exited(): void;
  disconnected(): void;
};

// One stream per tab. Only an explicit end frame stops the shared PTY.
export function openTerminal(handlers: Handlers, initial: Dimensions) {
  const url = new URL('/api/v1/terminal/stream', location.href);
  url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
  const socket = new WebSocket(url);
  socket.binaryType = 'arraybuffer';
  const encoder = new TextEncoder();
  let ready = false;
  let closed = false;
  let timer = window.setTimeout(lost, 10000);

  function close(notify?: () => void) {
    if (closed) return;
    closed = true;
    clearTimeout(timer);
    socket.close();
    notify?.();
  }

  function lost() { close(handlers.disconnected); }
  function control(frame: TerminalControl) {
    if (!closed && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(frame));
  }

  socket.onclose = socket.onerror = lost;
  socket.onopen = () => control({ type: 'attach', ...initial });
  socket.onmessage = ({ data }) => {
    if (closed) return;
    if (data instanceof ArrayBuffer) {
      if (!ready) return lost();
      return handlers.output(new Uint8Array(data));
    }
    let frame: TerminalEvent;
    try { frame = JSON.parse(data); } catch { return lost(); }
    if (ready && frame?.type === 'exit') return close(handlers.exited);
    if (!frame || frame.type === 'exit') return lost();
    if (frame.type === 'path') {
      if (!ready || typeof frame.path !== 'string') return lost();
      return handlers.moved(frame.path);
    }
    const { cols, rows } = frame;
    if (!Number.isInteger(cols) || !Number.isInteger(rows) || cols < 20 || cols > 400 || rows < 8 || rows > 200) return lost();
    if (ready && frame.type === 'resize') return handlers.resized(cols, rows);
    if (ready || frame.type !== 'ready') return lost();
    clearTimeout(timer);
    ready = true;
    if (cols !== initial.cols || rows !== initial.rows) control({ type: 'resize', ...initial });
    handlers.ready();
    if (frame.path) handlers.moved(frame.path);
  };

  return {
    send(data: string | Uint8Array) {
      if (!ready || closed || socket.readyState !== WebSocket.OPEN) return;
      const bytes = typeof data === 'string' ? encoder.encode(data) : data;
      // Bound a paste before sending its first byte. Never replay input on reconnect.
      if (socket.bufferedAmount + bytes.length > 1024 * 1024) return lost();
      const limit = 16 * 1024;
      for (let i = 0; i < bytes.length; i += limit) socket.send(bytes.slice(i, i + limit));
    },
    resize(cols: number, rows: number) {
      if (ready) control({ type: 'resize', cols, rows });
    },
    end() {
      if (!ready || closed) return;
      control({ type: 'end' });
      timer = window.setTimeout(lost, 10000);
    },
    detach: () => close(),
    dispose: () => close(),
  };
}
