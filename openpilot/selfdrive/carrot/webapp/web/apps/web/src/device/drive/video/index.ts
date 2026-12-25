import type { RoadVideoStatus } from '@carrot/protocol';
import { followPicture } from '../../onroad';
import { createLink } from './link';
import { canPlay, createPlayer } from './player';
import { createScenes, patienceMs, type Turn } from './scenes';

export type { Turn } from './scenes';
/** 'touch' waits for a touch of the user, 'outdated' for a new page. Everything else continues by itself. */
export type FeedStatus = 'idle' | 'connecting' | 'retrying' | 'live' | 'touch' | 'unsupported' | 'outdated'
  | Exclude<RoadVideoStatus, 'live'>;

/** Draws the values of a scene, over its picture if there is one. */
export interface Painter {
  /** Without a painter the bare video has to do. */
  state(): 'loading' | 'ready' | 'failed';
  /** 'outdated' when the values come from another version of the software. */
  paint(turn: Turn): 'drawn' | 'skipped' | 'outdated';
  reset(): void;
}

/** Plays one camera of the device. pause() keeps the last picture, stop() ends the viewing. */
export function createFeed(video: HTMLVideoElement, options: {
  path: string;
  status(state: FeedStatus): void;
  /** Absent for a camera without values. */
  painter?: Painter;
}) {
  const { painter } = options;
  let running = false;
  let sleep = () => {};
  let reason: RoadVideoStatus | undefined;
  let blocked = false;
  let outdated = false;
  /** Until then the last picture counts as live. */
  let fresh = 0;
  let begun = false;
  let shown: number | undefined;
  let told: FeedStatus = 'idle';

  const pictures = followPicture(video);
  const scenes = createScenes();
  const player = createPlayer(video, { blocked() { blocked = true; } });
  const link = createLink(options.path, {
    receive(packet) {
      if ('mime' in packet) return player.format(packet);
      if (!canPlay()) packet.picture = undefined;
      const order = scenes.receive(packet, performance.now());
      if (order === 'old') return;
      if (order === 'restart') {
        painter?.reset();
        player.restart();
      }
      player.append(packet);
    },
    reason(status) { reason = status; },
  });

  function status(now: number): FeedStatus {
    if (outdated) return 'outdated';
    if (now < fresh) return 'live';
    if (!canPlay() && painter?.state() === 'failed') return 'unsupported';
    if (blocked) return 'touch';
    if (reason && reason !== 'live') return reason;
    return begun ? 'retrying' : 'connecting';
  }

  function tell(state: FeedStatus) {
    if (state === told) return;
    told = state;
    options.status(state);
  }

  function turn() {
    sleep = pictures.next(turn);
    const now = performance.now();
    const frame = player.frame(now);
    const next = scenes.next(frame, now);
    let drawn = false;
    if (next && painter?.state() === 'ready') {
      const result = painter.paint(next);
      outdated = result === 'outdated';
      drawn = result === 'drawn';
    } else if (painter?.state() !== 'loading') {
      drawn = frame !== undefined && frame !== shown;
    }
    if (frame !== undefined && frame !== shown) blocked = false;
    shown = frame;
    if (drawn) {
      begun = true;
      fresh = now + patienceMs;
    }
    tell(status(now));
  }

  function pause() {
    if (!running) return;
    running = false;
    sleep();
    link.stop();
    player.stop();
    scenes.reset();
    reason = shown = undefined;
    blocked = false;
  }

  return {
    start() {
      if (running) return;
      if (!canPlay() && !painter) return tell('unsupported');
      running = true;
      // Coming back shows the last picture until the next one is there.
      if (begun) fresh = performance.now() + patienceMs;
      link.start();
      turn();
    },
    pause,
    stop() {
      pause();
      begun = outdated = false;
      fresh = 0;
      tell('idle');
    },
  };
}
