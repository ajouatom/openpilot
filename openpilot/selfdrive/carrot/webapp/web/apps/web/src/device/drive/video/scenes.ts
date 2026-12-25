import type { Scene } from './packet.ts';

/** The camera's pictures a second. */
export const rate = 20;
/** So long the last picture stays before the screen goes on without video, or the page says why it stopped. */
export const patienceMs = 1500;
// A number this much lower is a restarted camera, not a scene that a new connection repeats.
const rewind = 64;
// Scenes wait only for their picture. More of them means that nothing is being drawn.
const capacity = 200;

export type Turn = { scenes: Scene[]; video: boolean };

/**
 * Pairs the values with the picture on screen. Values wait until their own picture is shown, and every
 * one of them is played in order. Without moving pictures the values go on alone.
 */
export function createScenes() {
  let held: Scene[] = [];
  let newest: number | undefined;
  let shown: number | undefined;
  /** Until then a picture is still expected. */
  let patience = 0;

  function reset() {
    held = [];
    newest = shown = undefined;
    patience = 0;
  }

  return {
    reset,
    /** 'restart' when the camera started over and everything before it is void. */
    receive(scene: Scene, now: number): 'new' | 'old' | 'restart' {
      let result: 'new' | 'restart' = 'new';
      if (newest !== undefined && scene.frame <= newest) {
        if (newest - scene.frame <= rewind) return 'old';
        reset();
        result = 'restart';
      }
      // The first picture takes a moment to appear. Do not show the road without it meanwhile.
      if (scene.picture && !patience) patience = now + patienceMs;
      newest = scene.frame;
      held.push(scene);
      if (held.length > capacity) held.shift();
      return result;
    },
    /** What to draw now, given the number of the picture on screen. Nothing when that did not change. */
    next(frame: number | undefined, now: number): Turn | undefined {
      if (frame !== undefined && frame !== shown) {
        shown = frame;
        patience = now + patienceMs;
      }
      const video = now < patience;
      if (video && shown === undefined) return;
      const end = video ? held.findIndex(scene => scene.frame > shown!) : -1;
      const scenes = held.splice(0, end < 0 ? held.length : end);
      return scenes.length ? { scenes, video } : undefined;
    },
  };
}
