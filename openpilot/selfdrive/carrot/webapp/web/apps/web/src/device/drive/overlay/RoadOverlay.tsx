import { createEffect, onSettled } from 'solid-js';
import { hudColors } from '@/widgets/drive-workspace/cluster-hud';
import type { Readings } from '../frame-sync';
import { fresh } from '../frame-sync';
import { paint } from './paint';
import { createScene, type View } from './scene';
import type { RoadStyle } from './style';

/** The part of the picture the pane shows. The canvas uses the video's own object-fit. */
function visiblePart(canvas: HTMLCanvasElement, display: string): View {
  const { width, height, clientWidth, clientHeight } = canvas;
  const [across, down] = [clientWidth / width, clientHeight / height];
  const scale = (display === 'fit' ? Math.min(across, down) : Math.max(across, down)) * (display === 'crop' ? 1.25 : 1);
  const [halfWidth, halfHeight] = scale > 0
    ? [Math.min(width, clientWidth / scale) / 2, Math.min(height, clientHeight / scale) / 2] : [width / 2, height / 2];
  return {
    width, height, pixel: scale > 0 ? 1 / scale : 1,
    visible: {
      left: width / 2 - halfWidth, right: width / 2 + halfWidth, top: height / 2 - halfHeight, bottom: height / 2 + halfHeight,
    },
  };
}

/** Drawn only from readings matched to the frame on screen. Without a match the road is gone. */
export function RoadOverlay(props: { video: HTMLVideoElement; readings?: Readings; style: RoadStyle; display: string }) {
  let canvas!: HTMLCanvasElement;
  const scene = createScene(hudColors);
  let drawn = false;

  function clear() {
    scene.reset();
    if (drawn) canvas.getContext('2d')?.clearRect(0, 0, canvas.width, canvas.height);
    drawn = false;
  }

  function draw(readings: Readings | undefined, style: RoadStyle, display: string) {
    const { videoWidth, videoHeight } = props.video;
    if (!readings?.model || !videoWidth || !videoHeight) return clear();
    // Sharp badges on a small stream, without a surface larger than the picture needs.
    const scale = Math.max(1, Math.min(2, Math.ceil(1280 / videoWidth)));
    if (canvas.width !== videoWidth * scale || canvas.height !== videoHeight * scale) {
      canvas.width = videoWidth * scale;
      canvas.height = videoHeight * scale;
      scene.reset();
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    const radar = fresh(readings.radarState);
    const car = fresh(readings.carState);
    const control = fresh(readings.carControl);
    const steering = fresh(readings.controlsState);
    const device = fresh(readings.deviceState);
    const shapes = scene.build({
      model: readings.model, rpy: readings.rpy, sensor: readings.sensor,
      radar: radar && 'leadOne' in radar ? radar : undefined,
      device: device && 'deviceType' in device ? device.deviceType : undefined,
      cluster: car && 'vEgo' in car ? car.cluster : undefined,
      laneMode: !!steering && 'curvature' in steering && steering.activeLaneLine === true,
      engaged: control && 'longActive' in control ? control.longActive : undefined,
    }, visiblePart(canvas, display), style, performance.now());
    paint(ctx, shapes, getComputedStyle(canvas).fontFamily);
    canvas.dataset.shapes = String(shapes.length);
    drawn = true;
  }

  onSettled(() => clear);
  createEffect(() => [props.readings, props.style, props.display] as const, ([readings, style, display]) => draw(readings, style, display));
  return <canvas ref={canvas} class="live-drive-video drive-road__overlay" aria-hidden="true" />;
}
