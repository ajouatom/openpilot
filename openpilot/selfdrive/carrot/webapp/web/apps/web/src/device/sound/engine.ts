export type EngineSound = ReturnType<typeof createEngineSound>;

/** The engine sound of the virtual gears in this browser, over /ws/engine_sound. */
export function createEngineSound(_opts: { volume: () => number }) {
  return {
    /** Call from a touch: a browser starts no sound later. */
    play(_on: boolean) {},
    status: () => ({ on: false, running: false, delay: null as number | null, gaps: 0 }),
  };
}
