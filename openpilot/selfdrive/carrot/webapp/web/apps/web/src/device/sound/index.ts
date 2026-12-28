import { createEffect, createMemo, createSignal, onCleanup, onSettled } from 'solid-js';
import { readSoundAsset, readSoundConfig, type SoundClip, type SoundConfig } from '@carrot/protocol';
import type { DeviceStream } from '../stream';
import { nextCue, readSound, type Reading } from './cues';

export type PlaybackStatus = 'off' | 'ready' | 'waiting' | 'blocked' | 'unsupported' | 'failed';
interface Options {
  stream: DeviceStream;
  supported: () => boolean;
  enabled: () => boolean;
  volume: () => number;
}
interface Track {
  kind: 'sample' | 'alert' | 'countdown';
  request: AbortController;
  loop: boolean;
  source?: AudioBufferSourceNode;
}

export function createPlayback(opts: Options) {
  const Audio = window.AudioContext ?? (window as Window & { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
  const supported = () => !!Audio && opts.supported();
  const [visible, setVisible] = createSignal(!document.hidden);
  const [running, setRunning] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [config, setConfig] = createSignal<SoundConfig>();
  const [fresh, setFresh] = createSignal(false);
  const [preview, setPreview] = createSignal(0);
  const [attempt, setAttempt] = createSignal(0);
  const live = createMemo(() => supported() && visible() && opts.enabled());
  const buffers = new Map<string, AudioBuffer>();
  let context: AudioContext | undefined;
  let gain: GainNode | undefined;
  let track: Track | undefined;
  let previous: Reading | undefined | null;

  function status(): PlaybackStatus {
    if (!supported()) return 'unsupported';
    if (failed()) return 'failed';
    if (!opts.enabled() && !preview()) return 'off';
    if (visible() && !running()) return 'blocked';
    return fresh() && running() && config() ? 'ready' : 'waiting';
  }

  function stop() {
    track?.request.abort();
    const source = track?.source;
    if (source) {
      source.onended = null;
      source.stop();
      source.disconnect();
    }
    track = undefined;
  }

  function stopSample() {
    if (track?.kind === 'sample') stop();
    if (!opts.enabled()) close();
    setPreview(0);
    if (!opts.enabled()) setFailed(false);
  }

  function reset() {
    stop();
    if (previous) previous = null;
    setFresh(false);
    setPreview(0);
    setFailed(false);
  }

  // The browser slider is independent of the device's speaker and engagement settings.
  function volume(value: number) {
    if (gain) gain.gain.value = Number.isFinite(value) ? Math.min(1, Math.max(0, value)) : 0;
  }
  createEffect(opts.volume, volume);

  function close() {
    if (!context) return;
    context.onstatechange = null;
    gain?.disconnect();
    void context.close().catch(() => {});
    context = gain = undefined;
    buffers.clear();
    setRunning(false);
  }

  // Only user gestures enter here. A saved preference must never trigger autoplay.
  function unlock() {
    if (!supported() || document.hidden) return;
    if (failed()) setAttempt(value => value + 1);
    setFailed(false);
    // Otherwise the iPhone's silent switch mutes the alerts without a sign.
    const session = (navigator as Navigator & { audioSession?: { type: string } }).audioSession;
    if (session) session.type = 'playback';
    try {
      if (!context || context.state === 'closed') {
        context = new Audio({ latencyHint: 'interactive' });
        gain = context.createGain();
        volume(opts.volume());
        gain.connect(context.destination);
        context.onstatechange = () => {
          if (context?.state !== 'running' && track?.kind === 'sample') stopSample();
          setRunning(context?.state === 'running');
        };
      }
      const audio = context;
      setRunning(audio.state === 'running');
      if (audio.state !== 'running') {
        void audio.resume().then(() => {
          if (audio === context) setRunning(audio.state === 'running');
        }).catch(() => {
          if (audio === context) setRunning(false);
        });
      }
    } catch {
      close();
      setFailed(true);
    }
  }

  async function play(clip: SoundClip, kind: Track['kind'], warning = false) {
    const audio = context;
    if (!audio || !gain || audio.state !== 'running' || document.hidden) return;
    stop();
    if (kind !== 'sample') setPreview(0);
    const current: Track = { kind, request: new AbortController(), loop: kind === 'alert' && !clip.once };
    track = current;
    try {
      let buffer = buffers.get(clip.asset);
      if (!buffer) {
        const blob = await readSoundAsset(clip.asset, current.request.signal);
        const bytes = await blob.arrayBuffer();
        if (track !== current) return;
        buffer = await audio.decodeAudioData(bytes);
        if (track !== current) return;
        if (buffers.size >= 12) buffers.delete(buffers.keys().next().value!);
        buffers.set(clip.asset, buffer);
      }
      // A decode can finish before the shared stream publishes its expiry timer.
      let warningMs: number | undefined;
      if (kind !== 'sample') {
        const reading = live() && readSound(opts.stream(), performance.now());
        if (!reading || warning !== !!reading.warningMs
          || (kind === 'countdown' && reading.countdown === undefined)) return stop();
        warningMs = reading.warningMs;
      }
      if (document.hidden || audio.state !== 'running') return stop();
      const source = audio.createBufferSource();
      source.buffer = buffer;
      source.loop = current.loop;
      source.connect(gain);
      source.onended = () => {
        source.disconnect();
        if (current !== track) return;
        track = undefined;
        if (kind === 'sample') stopSample();
      };
      source.start();
      // Bound the loop on the audio clock even when the main thread is busy.
      if (warningMs) source.stop(audio.currentTime + warningMs / 1000);
      current.source = source;
      setFailed(false);
    } catch {
      if (track !== current) return;
      stop();
      setFailed(true);
    }
  }

  // Fetch once per active session. A disabled browser can still audition a
  // single sample, without requesting any additional stream topics.
  const active = createMemo(() => running() && (live() || (visible() && supported() && !!preview())));
  createEffect(() => active() ? attempt() : undefined, revision => {
    setConfig(undefined);
    if (revision === undefined) return;
    const request = new AbortController();
    void readSoundConfig(request.signal).then(value => {
      if (!request.signal.aborted) setConfig(value);
    }).catch(() => {
      if (!request.signal.aborted) setFailed(true);
    });
    return () => request.abort();
  });

  createEffect(() => {
    const clips = live() && running() && config()?.clips;
    if (clips) return { clips, state: opts.stream() };
  }, input => {
    const reading = readSound(input?.state, performance.now());
    setFresh(!!reading && !reading.warningMs);
    if (!reading || !input) {
      if (previous) previous = null;
      if (track?.kind !== 'sample') stop();
      return;
    }
    const cue = nextCue(previous, reading, input.clips);
    previous = reading;
    if (!cue) return;
    if (cue === 'stop' || cue === 'stop-countdown') {
      if (track?.kind === 'countdown' || (cue === 'stop' && track?.kind === 'alert')) stop();
    } else if (cue === 'release') {
      // Finish the current syllable even if the alert was shorter than the decode.
      if (track) {
        track.loop = false;
        if (track.source) track.source.loop = false;
      }
    } else void play(cue.clip, cue.kind, !!reading.warningMs);
  });

  function sample() {
    if (!supported() || document.hidden || (track && track.kind !== 'sample')) return;
    unlock();
    setPreview(value => value + 1);
  }
  createEffect(() => preview() && running() && config()?.clips, value => {
    if (!value || (track && track.kind !== 'sample')) return;
    const clip = value.find(item => item.alert === 1) ?? value[0];
    if (clip) void play(clip, 'sample');
    else setFailed(true);
  });

  createEffect(createMemo(() => supported() ? opts.enabled() : undefined), enabled => {
    if (!enabled) {
      reset();
      close();
    }
  });
  onSettled(() => {
    function gesture() {
      if (live() && !running()) unlock();
    }
    function hide() {
      reset();
      if (!opts.enabled()) close();
      setVisible(false);
    }
    function visibility() {
      if (document.hidden) hide();
      else setVisible(true);
    }
    document.addEventListener('click', gesture, true);
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('pagehide', hide);
    window.addEventListener('pageshow', visibility);
    return () => {
      document.removeEventListener('click', gesture, true);
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', hide);
      window.removeEventListener('pageshow', visibility);
    };
  });
  onCleanup(() => { stop(); close(); });
  return { status, unlock, sample, stopSample };
}
