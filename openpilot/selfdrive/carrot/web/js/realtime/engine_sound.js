// The engine sound of the virtual gears in this browser (VirtualShiftOutput 2): carrot-server renders it and sends 10 ms of
// 16 bit mono a message over /ws/engine_sound, an empty message when a sound is over. Plain http has no AudioWorklet, and
// timers sleep in the background, so every message books its own place on the clock of the AudioContext.
// One page plays: the one that was told to in Tools > virtual gear shift (js/pages/virtual_shift.js), or its reload.
(() => {
  const KEY = "carrot.engineSound.page.v1", RATE = 48000, PIECES = 200;  // the queue is looked at every 2 s
  const START = 0.06, MOST = 0.25, SPARE = [0.01, 0.04];  // seconds in the queue: at first, at most, and at the tightest moment
  const Context = window.AudioContext || window.webkitAudioContext;
  const me = `${Date.now()}.${Math.random()}`;
  let on = false, context = null, volume = null, socket = null;
  // The last piece: its node, its samples, the frame it ends at, and whether the next one cannot simply follow it.
  let node = null, last = null, end = 0, jump = true;
  let lead = START, queue = 0, tightest = Infinity, count = 0, gaps = 0;

  function mark(value) {
    try { if (value) localStorage.setItem(KEY, value); else localStorage.removeItem(KEY); } catch (_) {}
  }
  function marked() {
    try { return localStorage.getItem(KEY); } catch (_) { return null; }
  }

  // From the piece's arrival to the ear, as far as the browser knows it.
  const delay = () => (queue ? Math.round((queue + (context.baseLatency || 0) + (context.outputLatency || 0)) * 1000) : null);

  function report() {
    volume.gain.value = window.CarrotWebSound?.status().webVolume ?? 1;
    if (queue && socket?.readyState === 1) socket.send(String(delay()));
  }

  // At `end`, followed by itself backwards and fading. That tail is heard only when the next piece does not follow at
  // once: a gap or a jump then never clicks.
  function book(piece) {
    const size = piece.length, buffer = context.createBuffer(1, 2 * size, RATE), samples = buffer.getChannelData(0);
    for (let i = 0; i < size; i += 1) {
      samples[i] = piece[i] * (jump ? i / size : 1);
      samples[2 * size - 1 - i] = piece[i] * (i / size);
    }
    if (!jump) node.stop(end / RATE);
    node = context.createBufferSource(); node.buffer = buffer; node.connect(volume); node.start(end / RATE);
    end += size; last = piece; jump = false;
  }

  function over() { node = last = null; end = 0; jump = true; }

  function take(data) {
    const pcm = new Int16Array(data);
    if (!pcm.length) { over(); return; }
    if (context?.state !== "running") return;
    const piece = Float32Array.from(pcm, (sample) => sample / 32768), now = context.currentTime * RATE;
    let spare = (end - now) / RATE;
    if (spare < 0) {  // a new sound, or the queue ran dry
      if (end) { gaps += 1; lead = Math.min(MOST, lead + 0.04); }
      spare = queue = lead; end = Math.ceil(now + lead * RATE);
      jump = true; count = 0; tightest = Infinity;
      report();
    }
    queue += (spare - queue) / 50;
    if (spare > lead + SPARE[1]) { jump = true; return; }  // held up on the way and now all at once: skip, do not stay late
    tightest = Math.min(tightest, spare); count += 1;
    if (count === PIECES) {
      const spares = tightest;
      count = 0; tightest = Infinity;
      report();
      if (spares > SPARE[1]) { lead = Math.max(START, lead - 0.01); jump = true; return; }  // 10 ms less
      if (spares < SPARE[0]) { lead = Math.min(MOST, lead + 0.01); book(last.slice().reverse()); jump = true; }  // 10 ms more
    }
    book(piece);
  }

  // Browsers start a sound only from a touch. After a reload that is the first one anywhere on the page.
  function unlock() {
    if (!on || !Context) return;
    if (!context) {
      context = new Context({ latencyHint: "interactive", sampleRate: RATE });
      volume = context.createGain(); volume.connect(context.destination);
    }
    if (context.state !== "running") context.resume().catch(() => {});
  }

  function connect() {
    if (!on || socket || !location.host) return;
    socket = new WebSocket(`${location.protocol === "https:" ? "wss:" : "ws:"}//${location.host}/ws/engine_sound`);
    socket.binaryType = "arraybuffer";
    socket.onopen = () => { if (context) report(); };
    socket.onmessage = (event) => take(event.data);
    socket.onclose = () => { socket = null; over(); window.setTimeout(connect, 1500); };
  }

  // Called from a touch.
  function play(value) {
    on = value; mark(on && me);
    if (on) { unlock(); connect(); } else socket?.close();
  }

  for (const touch of ["touchend", "click", "keydown"]) document.addEventListener(touch, unlock, { capture: true, passive: true });
  window.addEventListener("online", connect);
  // Another tab of this browser took over, or the output was changed there.
  window.addEventListener("storage", (event) => { if (event.key === KEY && event.newValue !== me) { on = false; socket?.close(); } });
  if (marked()) { on = true; mark(me); connect(); }

  window.CarrotEngineSound = Object.freeze({ play, status: () => ({ on, running: context?.state === "running", delay: delay(), gaps, lead }) });
})();
