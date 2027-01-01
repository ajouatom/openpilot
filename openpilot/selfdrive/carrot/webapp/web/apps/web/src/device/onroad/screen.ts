import fontUrl from '@onroad/fonts/PretendardVariable.ttf?url';
import moduleUrl from '@vision/carrot_vision.wasm?url';
import { compile, type Exports, fetchFile, once, trouble, write } from './module';
import { PictureTexture } from './picture';
import { createGl } from './webgl';

/** What lies under the values: a picture or nothing, and from which camera. */
export type OnroadShot = { wide: boolean; video: boolean };

/** The whole screen of the C3. No canvas needs more pixels than this. */
export const onroadSize = { width: 2160, height: 1080 };

/**
 * How large the camera and the drawing on its road are: as on the device, times the size at which the whole
 * picture is seen, or filling the place. The texts keep their size and place.
 */
export type OnroadCamera = 'device' | 'fill' | number;

/**
 * One drive screen on one canvas. The device's own Rust code draws it.
 * After an Error or a lost WebGL context, destroy it and open another one on a new canvas.
 */
export interface OnroadScreen {
  /**
   * The shown size in CSS pixels, of any shape, and the canvas pixels per CSS pixel. Sets the size of the canvas,
   * not its style. Small places get larger letters and fewer things. Shows the last values again right away.
   */
  resize(width: number, height: number, ratio: number, camera: OnroadCamera): void;
  /**
   * The next values, in order, on a steady clock. False when they come from another version of the software
   * or are damaged. The screen stays as it is then.
   */
  step(values: Uint8Array, seconds: number, shot: OnroadShot): boolean;
  /** Draws the last step, over the picture the video shows now. Does nothing when neither changed. */
  draw(video?: HTMLVideoElement): void;
  /** Whether the navigation app guides to a destination, by the last values. */
  guided(): boolean;
  /** Forgets what moved and what was shown before. */
  reset(): void;
  destroy(): void;
}

type ScreenExports = Exports & {
  screen_open(korean: number): number;
  screen_resize(width: number, height: number, pixels: number, camera: number): number;
  screen_reset(): void;
  screen_step(seconds: number, video: number, wide: number): number;
  screen_draw(texture: number): number;
  screen_guided(): number;
};

const loadModule = once(() => compile(moduleUrl));
const loadFont = once(async () => new Uint8Array(await (await fetchFile(fontUrl)).arrayBuffer()));

/** Starts loading early. Opening tells whether it worked. */
export function preloadOnroad() {
  loadModule().catch(() => {});
  loadFont().catch(() => {});
}

/**
 * Rejects when the browser cannot draw it (WebGL2, WebAssembly) or a file did not load.
 * The screen speaks Korean or English. Its font has no Chinese characters.
 */
export async function openOnroad(canvas: HTMLCanvasElement, { locale }: { locale: string }): Promise<OnroadScreen> {
  const [module, font] = await Promise.all([loadModule(), loadFont()]);
  const context = canvas.getContext('webgl2', { alpha: false, antialias: false, depth: false, stencil: false });
  if (!context) throw new Error('WebGL2 is not available');
  const gl = createGl(context, () => wasm.memory);
  // One instance per screen: dropping it frees everything it held.
  const instance = await WebAssembly.instantiate(module, gl.imports);
  let wasm = instance.exports as ScreenExports;
  let open = true;
  let stepped = false;
  /** Whether the canvas shows a picture. Undefined before the first drawing. */
  let drawn: boolean | undefined;

  function call<T>(work: () => T): T {
    if (!open) throw new Error('The drive screen is closed');
    try {
      return work();
    } catch (error) {
      open = false;
      throw error instanceof WebAssembly.RuntimeError ? new Error(trouble(wasm), { cause: error }) : error;
    }
  }
  const must = (done: number) => {
    if (!done) throw new Error(trouble(wasm));
    return done;
  };

  const texture = context.createTexture();
  const picture = new PictureTexture(context, texture);
  const pictureId = gl.texture(texture);
  call(() => {
    write(wasm, font);
    must(wasm.screen_open(Number(locale.startsWith('ko'))));
  });

  return {
    resize(width, height, ratio, camera) {
      const pixels = Math.max(1, Math.round(width * ratio));
      const share = camera === 'device' ? 0 : camera === 'fill' ? -1 : camera;
      const rows = call(() => must(wasm.screen_resize(width, height, pixels, share)));
      if (canvas.width !== pixels || canvas.height !== rows) {
        canvas.width = pixels;
        canvas.height = rows;
      }
      // Changing the size clears the canvas, and another size may show other things.
      if (drawn !== undefined) call(() => must(wasm.screen_draw(drawn ? pictureId : 0)));
    },
    step(values, seconds, { video, wide }) {
      return call(() => {
        write(wasm, values);
        const read = wasm.screen_step(seconds, Number(video), Number(wide)) !== 0;
        stepped ||= read;
        return read;
      });
    },
    draw(video) {
      const under = video ? picture.update(video) : 'none';
      const covered = under !== 'none';
      if (!stepped && under !== 'new' && covered === drawn) return;
      call(() => must(wasm.screen_draw(covered ? pictureId : 0)));
      [stepped, drawn] = [false, covered];
    },
    guided: () => call(() => wasm.screen_guided() !== 0),
    reset: () => call(() => wasm.screen_reset()),
    destroy() {
      if (!open) return;
      open = false;
      wasm = undefined!;
      // Phones allow only a few contexts. Do not wait for the garbage collector.
      context.getExtension('WEBGL_lose_context')?.loseContext();
    },
  };
}
