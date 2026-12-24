import type { HudColors } from '@/widgets/drive-workspace/cluster-hud';
import {
  band, buildBarrier, buildRibbon, createProjection, easeLine, easing, roadCamera, sampleLine,
  type Model, type Point, type Project, type ReadingWith, type Ribbon, type RoadLine,
} from './projection.ts';
import type { RoadStyle } from './style';

type Radar = ReadingWith<'leadOne'>;
type Track = Radar['tracks'][number];

export interface SceneInput {
  model: Model;
  radar?: Radar;
  /** Roll, pitch and yaw of a finished calibration. */
  rpy: readonly number[];
  sensor?: string | null;
  device?: string;
  cluster?: ReadingWith<'cluster'>['cluster'];
  laneMode: boolean;
  /** Undefined when the control state is not known. */
  engaged?: boolean;
}

export type Shape =
  | { kind: 'area'; ribbon: Ribbon; fill: string; alpha: number; fade?: boolean; stroke?: string; strokeAlpha?: number; width?: number }
  | { kind: 'line'; points: Point[]; stroke: string; alpha: number; width: number; dash?: number[]; offset?: number }
  | { kind: 'box'; x: number; y: number; width: number; height: number; radius: number; stroke: string; lineWidth: number }
  | { kind: 'badge'; text: string; x: number; y: number; size: number; fill: string }
  | { kind: 'text'; text: string; x: number; y: number; size: number };

/** The canvas, its part that is not cropped away, and canvas pixels per CSS pixel. */
export type View = { width: number; height: number; pixel: number; visible: { left: number; top: number; right: number; bottom: number } };

const pathDrop = 1.22; // The model path runs at camera height. Lanes already lie on the road.
const pathHalfWidth = 0.9;
const nearest = 10;
const farthest = 100;
const clamp = (value: number, low: number, high: number) => Math.min(Math.max(low, high), Math.max(low, value));
const dashes = [[], [14, 11], [10, 8], [26, 12], [18, 10, 5, 10], [30, 12], [12, 7], [20, 8, 4, 8], [8, 6]];

function drawPath(ribbon: Ribbon, style: { mode: number; fill: string; stroke?: string }, now: number): Shape[] {
  const { mode, fill, stroke } = style;
  const shapes: Shape[] = [{
    kind: 'area', ribbon, fill, fade: mode > 0, alpha: mode === 0 ? 0.42 : 0.5, stroke, strokeAlpha: 0.92, width: 2,
  }];
  if (mode >= 1 && mode <= 8) {
    const dash = dashes[mode];
    const cycle = dash.reduce((sum, v) => sum + v, 0);
    shapes.push({ kind: 'line', points: ribbon.center, stroke: fill, alpha: 0.78, width: 5.5, dash, offset: -(now / 120 % cycle) });
  } else if (mode >= 9 && mode <= 12) {
    const step = mode - 6;
    for (let i = 0; i + 2 < ribbon.left.length; i += step) {
      const cut = (points: Point[]) => points.slice(i, i + 3);
      shapes.push({
        kind: 'area', fill, alpha: 0.28, stroke, strokeAlpha: 0.92, width: 1.1,
        ribbon: { left: cut(ribbon.left), right: cut(ribbon.right), center: cut(ribbon.center) },
      });
    }
  } else if (mode >= 13) {
    const bands = [...(mode < 15 ? [[0, 0.18], [0.82, 1]] : []), ...(mode !== 14 ? [[0.38, 0.62]] : [])];
    for (const [from, to] of bands) {
      shapes.push({ kind: 'area', ribbon: band(ribbon, from, to), fill, alpha: 0.34, stroke, strokeAlpha: 0.92, width: 1.4 });
    }
  }
  return shapes;
}

type Box = { x: number; y: number; width: number; id: number };

/** Turns the readings of one presented frame into shapes. Keeps only what smooths the next frame. */
export function createScene(colors: HudColors) {
  let lines: { path: RoadLine; lanes: RoadLine[] } | undefined;
  let boxes: (Box | undefined)[] = [];
  let before = 0;
  // The car's own cruise target has ID 0. Radar tracks count from one.
  const sourceColor = (track: Track) => !track.radar ? colors.blue : track.trackId < 1 ? colors.limit : colors.amber;

  function reset() {
    lines = undefined;
    boxes = [];
    before = 0;
  }

  function leadBox(slot: number, lead: Track, path: RoadLine, project: Project, view: View, scale: number, amount: number): Box | undefined {
    const { visible } = view;
    const z = (sampleLine(path, 'z', lead.dRel) ?? 0) + pathDrop;
    const left = project(lead.dRel, -lead.yRel - 1.2, z);
    const right = project(lead.dRel, -lead.yRel + 1.2, z);
    if (!left || !right) return;
    const reach = visible.right - visible.left;
    const width = clamp(right.x - left.x, 120 * scale, Math.min(800 * scale, reach * 0.8));
    const inset = Math.min(width / 2 + 10 * scale, reach / 2);
    const next: Box = {
      x: clamp((left.x + right.x) / 2, visible.left + inset, visible.right - inset),
      y: clamp((left.y + right.y) / 2, visible.top + width * 0.8, visible.bottom - 80 * scale),
      width, id: lead.trackId,
    };
    const old = boxes[slot];
    if (old?.id === next.id) {
      for (const key of ['x', 'y', 'width'] as const) next[key] = old[key] + (next[key] - old[key]) * amount;
    }
    return next;
  }

  function build(input: SceneInput, view: View, style: RoadStyle, now: number): Shape[] {
    const camera = roadCamera(input.sensor, input.device);
    if (!camera) {
      reset();
      return [];
    }
    const { model, radar, cluster } = input;
    const { visible } = view;
    const elapsed = before ? now - before : Infinity;
    before = now;
    const project = createProjection(camera, input.rpy, view.width, view.height);
    const path = easeLine(lines?.path, model.path, easing(elapsed, 110));
    const lanes = model.laneLines.map((line, i) => easeLine(lines?.lanes[i], line, easing(elapsed, 140)));
    lines = { path, lanes };
    const shapes: Shape[] = [];
    // Readability floors for badges. The road itself follows the picture exactly.
    const unit = clamp(view.width / camera.width, 0.45, 2);
    const label = (size: number, floor: number) => Math.max(size * unit, floor * view.pixel);
    const lead = radar?.leadOne ?? undefined;
    const reach = Math.min(clamp(path.x.at(-1) ?? 0, nearest, farthest), lead?.dRel ?? Infinity);

    if (style.lanes >= 1) {
      lanes.forEach((line, i) => {
        const probability = clamp(model.laneLineProbs[i] ?? 0, 0, 0.9);
        const seen = probability >= 0.02 ? probability : probability >= 0.003 ? clamp(probability * 6, 0.02, 0.12) : 0;
        if (!seen) return;
        const code = i === 1 ? cluster?.leftLaneLine : i === 2 ? cluster?.rightLaneLine : undefined;
        const yellow = code !== undefined && Math.floor(code / 10) === 2;
        const fill = yellow ? style.yellowLane : colors.white;
        const alpha = probability >= 0.02 ? clamp(seen, 0.12, 0.7) : clamp(seen * 3, 0.16, 0.26);
        const halfWidth = Math.max(yellow ? 0.025 : 0.01, 0.025 * seen) * 1.4;
        // The car reports a double line with the last digit.
        const shifts = code !== undefined && code % 10 === 4 ? [0, i === 1 ? -0.3 : 0.3] : [0];
        for (const shift of shifts) {
          const ribbon = buildRibbon(project, line, { halfWidth, distance: reach, shift });
          shapes.push({ kind: 'area', ribbon, fill, alpha, stroke: fill, strokeAlpha: 0.22, width: 1 });
        }
      });
    }
    if (style.lanes >= 2) {
      model.roadEdges.forEach((line, i) => {
        const ribbon = buildRibbon(project, line, { halfWidth: 0.025, distance: reach });
        const alpha = clamp(1 - (model.roadEdgeStds[i] ?? 0.4), 0.12, 0.66);
        shapes.push({ kind: 'area', ribbon, fill: colors.limit, alpha, stroke: colors.limit, strokeAlpha: 0.28, width: 1 });
      });
    }
    if (style.lanes >= 0) {
      const off = input.engaged === false;
      const color = off ? style.offColor : input.laneMode ? style.laneColor : style.color;
      // Twenty selects the colour automatically. Without a lead that is outlined green.
      const index = color >= 20 ? 13 : color;
      const braking = cluster?.brakeLights === true;
      const ribbon = buildRibbon(project, path, {
        halfWidth: pathHalfWidth * clamp(style.width / 100, 0.1, 2), distance: Math.max(0, reach - 2), drop: pathDrop,
      });
      shapes.push(...drawPath(ribbon, {
        mode: input.laneMode ? style.laneMode : style.mode, fill: style.palette[index % 10],
        stroke: braking ? colors.limit : index >= 10 ? colors.white : undefined,
      }, now));
    }
    for (const [blocked, shift] of [[cluster?.leftBlindspot, -1.7], [cluster?.rightBlindspot, 1.7]] as const) {
      if (!blocked) continue;
      const ribbon = buildBarrier(project, path, shift, 40);
      shapes.push({ kind: 'area', ribbon, fill: colors.amber, alpha: 0.48, stroke: colors.amber, strokeAlpha: 0.84, width: 1.2 });
    }

    const next: (Box | undefined)[] = [];
    // The cars ahead: a box for the followed vehicle and one for the vehicle before it.
    const second = radar?.leadTwo?.radar && lead && radar.leadTwo.dRel > lead.dRel + 3 ? radar.leadTwo : undefined;
    [lead, second].forEach((track, slot) => {
      const box = track && leadBox(slot, track, path, project, view, view.width / camera.width, easing(elapsed, slot ? 224 : 308));
      next[slot] = box;
      if (!track || !box) return;
      const height = box.width * 0.8;
      shapes.push({
        kind: 'box', x: box.x - box.width / 2, y: box.y - height, width: box.width, height,
        radius: 15 * unit, stroke: slot ? colors.override : sourceColor(track), lineWidth: (slot ? 2.2 : 3) * unit,
      });
      if (slot) return;
      const seen = model.lead && model.lead.prob > 0.5 ? Math.max(0, model.lead.x - 1.52) : 0;
      const badges = [
        ...(track.radar ? [{ distance: track.dRel, fill: sourceColor(track) }] : []),
        ...(seen > 0 ? [{ distance: seen, fill: colors.blue }] : []),
      ];
      const size = label(40, 14);
      badges.forEach((item, i) => {
        const offset = (i - (badges.length - 1) / 2) * Math.max(160 * unit, size * 3.2);
        shapes.push({
          kind: 'badge', text: item.distance.toFixed(item.distance < 10 ? 1 : 0), fill: item.fill, size,
          x: box.x + offset, y: Math.min(box.y + 25 * unit + size / 2, visible.bottom - size),
        });
      });
    });
    boxes = next;

    if (style.radar > 0 && radar) {
      const ground = lanes[2] ?? path;
      const tracks = radar.tracks.length ? radar.tracks
        : [radar.leadOne, radar.leadTwo].filter(track => !!track);
      for (const track of tracks) {
        if (track.dRel <= 2.5) continue;
        const z = (sampleLine(ground, 'z', track.dRel) ?? 0) - 0.61;
        const center = project(track.dRel, -track.yRel, z);
        if (!center) continue;
        const size = label(40, 14);
        const speed = Math.hypot(track.vLead, track.vLat);
        if (speed <= 3) {
          if (style.radar >= 3) shapes.push({ kind: 'text', text: '*', x: center.x, y: center.y, size });
          continue;
        }
        const closing = track.vLead < 0;
        const seconds = style.radarSeconds;
        const ahead = seconds > 0 && Math.abs(track.vLead) > 3
          ? project(Math.max(2, track.dRel + track.vLead * seconds), -(track.yRel + track.vLat * seconds), z) : undefined;
        if (ahead) shapes.push({
          kind: 'line', points: [center, ahead], stroke: closing ? colors.limit : colors.carrot, alpha: 0.94, width: Math.max(3 * unit, 1.6),
        });
        const fill = !track.radar ? colors.blue : closing ? colors.limit : colors.amber;
        const shown = speed * (style.metric ? 3.6 : 2.2369363) * (closing ? -1 : 1);
        shapes.push({ kind: 'badge', text: shown.toFixed(0), fill, size, x: center.x, y: center.y });
        if (style.radar >= 2) {
          const detail = label(30, 12);
          shapes.push({ kind: 'text', text: track.yRel.toFixed(1), x: center.x, y: center.y - size, size: detail },
            { kind: 'text', text: track.dRel.toFixed(1), x: center.x, y: center.y + size, size: detail });
        }
      }
    }
    return shapes;
  }
  return { build, reset };
}
