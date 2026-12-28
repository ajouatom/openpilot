/** Which page of this browser plays. The installed web uses the same key. */
const KEY = 'carrot.engineSound.page.v1';
const RATE = 48000;
/** The queue is looked at every 2 s. */
const PIECES = 200;
/** Seconds in the queue: at first, at most, and at the tightest moment. */
const START = 0.06, MOST = 0.25, SPARE = [0.01, 0.04];

export type EngineSound = ReturnType<typeof createEngineSound>;

/**
 * The engine sound of the virtual gears in this browser (VirtualShiftOutput 2): the device renders it and sends 10 ms of
 * 16 bit mono a message over /ws/engine_sound, an empty message when a sound is over. Plain http has no AudioWorklet, and
 * timers sleep in the background, so every message books its own place on the clock of the AudioContext.
 * One page plays: the one that was told to in the virtual gear shift page, or its reload.
 */
export function createEngineSound(opts: { volume: () => number }) {
  const Context = window.AudioContext ?? (window as Window & { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
  const me = `${Date.now()}.${Math.random()}`;
  let on = false;
  let audio: { context: AudioContext; volume: GainNode } | undefined;
  let socket: WebSocket | undefined;
  // The last piece, the frame it ends at, and whether the next one cannot simply follow it.
  let last: { node: AudioBufferSourceNode; piece: Float32Array } | undefined;
  let end = 0, jump = true;
  let lead = START, queue = 0, tightest = Infinity, count = 0, gaps = 0;

  function mark(value?: string) {
    try {
      if (value) localStorage.setItem(KEY, value);
      else localStorage.removeItem(KEY);
    } catch { /* Without storage the sound only ends with a reload. */ }
  }
  function marked() {
    try { return localStorage.getItem(KEY); } catch { return null; }
  }

  /** From the piece's arrival to the ear, as far as the browser knows it. */
  function delay() {
    if (!queue || !audio) return null;
    const { baseLatency, outputLatency } = audio.context;
    return Math.round((queue + (baseLatency || 0) + (outputLatency || 0)) * 1000);
  }

  function report() {
    if (audio) audio.volume.gain.value = opts.volume();
    if (queue && socket?.readyState === 1) socket.send(String(delay()));
  }

  // At `end`, followed by itself backwards and fading. That tail is heard only when the next piece does not follow at
  // once: a gap or a jump then never clicks.
  function book({ context, volume }: NonNullable<typeof audio>, piece: Float32Array) {
    const size = piece.length;
    const buffer = context.createBuffer(1, 2 * size, RATE);
    const samples = buffer.getChannelData(0);
    for (let i = 0; i < size; i += 1) {
      samples[i] = piece[i] * (jump ? i / size : 1);
      samples[2 * size - 1 - i] = piece[i] * (i / size);
    }
    if (!jump) last?.node.stop(end / RATE);
    const node = context.createBufferSource();
    node.buffer = buffer;
    node.connect(volume);
    node.start(end / RATE);
    end += size;
    last = { node, piece };
    jump = false;
  }

  function over() {
    last = undefined;
    end = 0;
    jump = true;
  }

  function take(data: ArrayBuffer) {
    const pcm = new Int16Array(data);
    if (!pcm.length) return over();
    if (audio?.context.state !== 'running') return;
    const piece = Float32Array.from(pcm, sample => sample / 32768);
    const now = audio.context.currentTime * RATE;
    let spare = (end - now) / RATE;
    if (spare < 0) { // a new sound, or the queue ran dry
      if (end) {
        gaps += 1;
        lead = Math.min(MOST, lead + 0.04);
      }
      spare = queue = lead;
      end = Math.ceil(now + lead * RATE);
      jump = true;
      count = 0;
      tightest = Infinity;
      report();
    }
    queue += (spare - queue) / 50;
    if (spare > lead + SPARE[1]) { // held up on the way and now all at once: skip, do not stay late
      jump = true;
      return;
    }
    tightest = Math.min(tightest, spare);
    count += 1;
    if (count === PIECES) {
      const spares = tightest;
      count = 0;
      tightest = Infinity;
      report();
      if (spares > SPARE[1]) { // 10 ms less
        lead = Math.max(START, lead - 0.01);
        jump = true;
        return;
      }
      if (spares < SPARE[0] && last) { // 10 ms more
        lead = Math.min(MOST, lead + 0.01);
        book(audio, last.piece.slice().reverse());
        jump = true;
      }
    }
    book(audio, piece);
  }

  // Browsers start a sound only from a touch. After a reload that is the first one anywhere on the page.
  function unlock() {
    if (!on || !Context) return;
    if (!audio) {
      const context = new Context({ latencyHint: 'interactive', sampleRate: RATE });
      audio = { context, volume: context.createGain() };
      audio.volume.connect(context.destination);
    }
    if (audio.context.state !== 'running') audio.context.resume().catch(() => {});
  }

  function connect() {
    if (!on || socket) return;
    socket = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws/engine_sound`);
    socket.binaryType = 'arraybuffer';
    socket.onopen = report;
    socket.onmessage = event => take(event.data);
    socket.onclose = () => {
      socket = undefined;
      over();
      window.setTimeout(connect, 1500);
    };
  }

  /** Call from a touch: a browser starts no sound later. */
  function play(value: boolean) {
    on = value;
    mark(on ? me : undefined);
    if (on) {
      unlock();
      connect();
    } else socket?.close();
  }

  for (const touch of ['touchend', 'click', 'keydown']) document.addEventListener(touch, unlock, { capture: true, passive: true });
  window.addEventListener('online', connect);
  // Another tab of this browser took over, or the output was changed there.
  window.addEventListener('storage', event => {
    if (event.key !== KEY || event.newValue === me) return;
    on = false;
    socket?.close();
  });
  if (marked()) {
    on = true;
    mark(me);
    connect();
  }

  return {
    play,
    status: () => ({ on, running: audio?.context.state === 'running', delay: delay(), gaps, lead }),
  };
}
