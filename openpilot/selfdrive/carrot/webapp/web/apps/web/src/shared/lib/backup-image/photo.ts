// jsQR reads flat, evenly lit codes. A phone photo of a dense backup code is neither, so find
// the code here, undo its perspective and hand jsQR a clean picture of the same modules.
type Point = [number, number];
type Finder = { x: number; y: number; module: number; votes: number };
type Gray = { data: Uint8ClampedArray | Float32Array; width: number; height: number };
type Pixels = { data: Uint8ClampedArray; width: number; height: number };
/** Maps a module position (0,0 is the outer corner) to the photo. */
type Transform = (u: number, v: number) => Point;

function luminance({ data, width, height }: Pixels): Gray {
  const gray = new Uint8ClampedArray(width * height);
  for (let i = 0; i < gray.length; i++) gray[i] = data[i * 4] * 0.3 + data[i * 4 + 1] * 0.59 + data[i * 4 + 2] * 0.11;
  return { data: gray, width, height };
}

/** Mean brightness around a point, so a shadow across the photo does not read as ink. */
function neighbourhood({ data, width, height }: Gray) {
  const sums = new Float64Array((width + 1) * (height + 1));
  for (let y = 0; y < height; y++) {
    let row = 0;
    for (let x = 0; x < width; x++) {
      row += data[y * width + x];
      sums[(y + 1) * (width + 1) + x + 1] = sums[y * (width + 1) + x + 1] + row;
    }
  }
  return (x: number, y: number, radius: number) => {
    const left = Math.max(0, Math.round(x - radius)), right = Math.min(width, Math.round(x + radius) + 1);
    const top = Math.max(0, Math.round(y - radius)), bottom = Math.min(height, Math.round(y + radius) + 1);
    if (right <= left || bottom <= top) return 128;
    const at = (py: number, px: number) => sums[py * (width + 1) + px];
    return (at(bottom, right) - at(top, right) - at(bottom, left) + at(top, left)) / ((right - left) * (bottom - top));
  };
}

type Mean = ReturnType<typeof neighbourhood>;

/** Dark pixels against their surroundings. A lower level separates blurred modules that touch. */
function binarize(gray: Gray, mean: Mean, level: number) {
  const { data, width, height } = gray;
  const radius = Math.max(12, Math.round(Math.max(width, height) / 24));
  const ink = new Uint8Array(width * height);
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) ink[y * width + x] = data[y * width + x] < mean(x, y, radius) * level ? 1 : 0;
  }
  return ink;
}

/** Module size when five runs match a finder's 1:1:3:1:1. */
function ratio(runs: number[]) {
  const total = runs.reduce((sum, run) => sum + run, 0);
  if (total < 14 || runs.some(run => run < 1)) return;
  const unit = total / 7;
  return [1, 1, 3, 1, 1].every((want, i) => Math.abs(runs[i] - unit * want) <= unit * (want === 3 ? 0.9 : 0.55)) ? unit : undefined;
}

function finders(ink: Uint8Array, width: number, height: number) {
  /** Walk outward from a point inside the centre block, returning its middle and module size. */
  function check(x: number, y: number, dx: number, dy: number, limit: number) {
    const at = (step: number) => {
      const px = x + dx * step, py = y + dy * step;
      return px >= 0 && py >= 0 && px < width && py < height ? ink[py * width + px] : -1;
    };
    if (at(0) !== 1) return;
    const runs = [0, 0, 1, 0, 0];
    const ends = [0, 0];
    for (const [way, sign] of [[0, -1], [1, 1]] as const) {
      let step = sign;
      for (const [index, colour] of [[2, 1], [2 + sign, 0], [2 + sign * 2, 1]] as const) {
        while (at(step) === colour && runs[index] <= limit) { runs[index]++; step += sign; }
        if (index === 2) ends[way] = step;
      }
    }
    const unit = ratio(runs);
    return unit === undefined ? undefined : { middle: (ends[0] + ends[1]) / 2, unit };
  }

  const found: Finder[] = [];
  for (let y = 0; y < height; y += 2) {
    const runs = [0, 0, 0, 0, 0];
    let colour = 0;
    for (let x = 0; x <= width; x++) {
      const next = x < width ? ink[y * width + x] : -1;
      if (next === colour) { runs[4]++; continue; }
      const unit = colour === 1 ? ratio(runs) : undefined;
      if (unit !== undefined) {
        const cx = Math.round(x - runs[4] - runs[3] - runs[2] / 2);
        const vertical = check(cx, y, 0, 1, unit * 6);
        const cy = vertical && Math.round(y + vertical.middle);
        const horizontal = cy !== undefined ? check(cx, cy, 1, 0, unit * 6) : undefined;
        if (vertical && horizontal && cy !== undefined && Math.max(vertical.unit, horizontal.unit) < 2 * Math.min(vertical.unit, horizontal.unit)) {
          const px = cx + horizontal.middle;
          const module = (vertical.unit + horizontal.unit) / 2;
          const same = found.find(item => Math.hypot(item.x - px, item.y - cy) < item.module * 2);
          if (same) {
            const votes = same.votes + 1;
            same.x += (px - same.x) / votes;
            same.y += (cy - same.y) / votes;
            same.module += (module - same.module) / votes;
            same.votes = votes;
          } else found.push({ x: px, y: cy, module, votes: 1 });
        }
      }
      runs.shift();
      runs.push(1);
      colour = next;
    }
  }
  return found.sort((a, b) => b.votes * b.module - a.votes * a.module).slice(0, 9);
}

/** Every way three candidates can be the top-left, top-right and bottom-left corners, most likely first. */
function* corners(found: Finder[]) {
  const sets: { score: number; set: [Finder, Finder, Finder] }[] = [];
  for (const corner of found) {
    for (const right of found) {
      for (const below of found) {
        if (corner === right || corner === below || right === below) continue;
        const ux = right.x - corner.x, uy = right.y - corner.y, vx = below.x - corner.x, vy = below.y - corner.y;
        const u = Math.hypot(ux, uy), v = Math.hypot(vx, vy);
        const sine = (ux * vy - uy * vx) / (u * v);
        const sizes = [corner.module, right.module, below.module];
        const spread = Math.max(...sizes) / Math.min(...sizes);
        const stretch = Math.max(u, v) / Math.min(u, v);
        if (sine < 0.6 || spread > 2.2 || stretch > 2.2 || Math.min(u, v) < corner.module * 12) continue;
        // A real finder is crossed by many scan lines; a lookalike among the data only by one or two.
        const doubt = 3 / corner.votes + 3 / right.votes + 3 / below.votes;
        sets.push({ score: doubt + (1 - sine) + (spread - 1) / 2 + (stretch - 1) / 2, set: [corner, right, below] });
      }
    }
  }
  for (const { set } of sets.sort((a, b) => a.score - b.score).slice(0, 6)) yield set;
}

/** Least-squares fit of value = slope * position + offset. */
function line(points: Point[]): Point {
  const n = points.length;
  const mx = points.reduce((sum, p) => sum + p[0], 0) / n, my = points.reduce((sum, p) => sum + p[1], 0) / n;
  let top = 0, bottom = 0;
  for (const [x, y] of points) { top += (x - mx) * (y - my); bottom += (x - mx) ** 2; }
  const slope = bottom ? top / bottom : 0;
  return [slope, my - slope * mx];
}

/** The four outer corners of one finder's dark ring, from lines fitted to its sides. */
function outline(ink: Uint8Array, width: number, height: number, finder: Finder, u: Point, v: Point): Point[] | undefined {
  const { x: cx, y: cy, module } = finder;
  const det = u[0] * v[1] - u[1] * v[0];
  const reach = module * 9;
  // Step from the centre block across the light ring onto the dark one.
  let start: Point | undefined;
  for (let step = module * 1.8; step < module * 4.5 && !start; step += 0.5) {
    const x = Math.round(cx + u[0] * step), y = Math.round(cy + u[1] * step);
    if (ink[y * width + x] === 1) start = [x, y];
    else if (step > module * 4) return;
  }
  if (!start) return;
  const seen = new Set<number>([start[1] * width + start[0]]);
  const queue = [start];
  const across = new Map<number, Point>(), along = new Map<number, Point>();
  const widen = (map: Map<number, Point>, key: number, value: number) => {
    const range = map.get(key);
    if (!range) map.set(key, [value, value]);
    else { range[0] = Math.min(range[0], value); range[1] = Math.max(range[1], value); }
  };
  for (let next = queue.pop(); next; next = queue.pop()) {
    const [x, y] = next;
    const dx = x - cx, dy = y - cy;
    const a = (dx * v[1] - dy * v[0]) / det, b = (dy * u[0] - dx * u[1]) / det;
    if (Math.abs(a) > reach || Math.abs(b) > reach) return; // Joined to something else.
    widen(across, Math.round(b), a);
    widen(along, Math.round(a), b);
    for (const [px, py] of [[x + 1, y], [x - 1, y], [x, y + 1], [x, y - 1]]) {
      const key = py * width + px;
      if (px < 0 || py < 0 || px >= width || py >= height || ink[key] !== 1 || seen.has(key)) continue;
      seen.add(key);
      queue.push([px, py]);
    }
  }
  const side = (map: Map<number, Point>, end: 0 | 1) => {
    const keys = [...map.keys()];
    const low = Math.min(...keys), high = Math.max(...keys), trim = (high - low) * 0.18;
    const points = keys.filter(key => key > low + trim && key < high - trim).map((key): Point => [key, map.get(key)![end] + (end ? 0.5 : -0.5)]);
    return points.length > 3 ? line(points) : undefined;
  };
  const left = side(across, 0), right = side(across, 1), top = side(along, 0), bottom = side(along, 1);
  if (!left || !right || !top || !bottom) return;
  const meet = ([m, c]: Point, [n, d]: Point): Point => {
    const a = (m * d + c) / (1 - m * n), b = n * a + d;
    return [cx + u[0] * a + v[0] * b, cy + u[1] * a + v[1] * b];
  };
  return [meet(left, top), meet(right, top), meet(right, bottom), meet(left, bottom)];
}

/** Homography through all given pairs, by least squares on normalized positions. */
function fit(pairs: [Point, Point][], size: number, scale: number): Transform | undefined {
  const rows = Array.from({ length: 8 }, () => new Array<number>(9).fill(0));
  for (const [[um, vm], [xp, yp]] of pairs) {
    const u = um / size, v = vm / size, x = xp / scale, y = yp / scale;
    for (const row of [[u, v, 1, 0, 0, 0, -u * x, -v * x, x], [0, 0, 0, u, v, 1, -u * y, -v * y, y]]) {
      for (let i = 0; i < 8; i++) for (let j = 0; j < 9; j++) rows[i][j] += row[i] * row[j];
    }
  }
  for (let i = 0; i < 8; i++) {
    let pivot = i;
    for (let r = i + 1; r < 8; r++) if (Math.abs(rows[r][i]) > Math.abs(rows[pivot][i])) pivot = r;
    if (Math.abs(rows[pivot][i]) < 1e-12) return;
    [rows[i], rows[pivot]] = [rows[pivot], rows[i]];
    for (let r = 0; r < 8; r++) {
      if (r === i) continue;
      const factor = rows[r][i] / rows[i][i];
      for (let j = i; j < 9; j++) rows[r][j] -= factor * rows[i][j];
    }
  }
  const h = rows.map((row, i) => row[8] / row[i]);
  return (um, vm) => {
    const u = um / size, v = vm / size, w = h[6] * u + h[7] * v + 1;
    return [(h[0] * u + h[1] * v + h[2]) / w * scale, (h[3] * u + h[4] * v + h[5]) / w * scale];
  };
}

function alignments(size: number) {
  const version = (size - 17) / 4;
  if (version < 2) return [];
  const count = Math.floor(version / 7) + 2;
  const step = version === 32 ? 26 : Math.ceil((size - 13) / (2 * count - 2)) * 2;
  return [6, ...Array.from({ length: count - 1 }, (_, i) => size - 7 - (count - 2 - i) * step)];
}

function read(gray: Gray, mean: Mean, size: number, pairs: [Point, Point][]) {
  const { data, width, height } = gray;
  const scale = Math.max(width, height);
  const known = [...pairs];
  let map = fit(known, size, scale);
  if (!map) return;
  const sample = ([x, y]: Point) => {
    const px = Math.min(width - 2, Math.max(0, x - 0.5)), py = Math.min(height - 2, Math.max(0, y - 0.5));
    const ix = Math.floor(px), iy = Math.floor(py), fx = px - ix, fy = py - iy, i = iy * width + ix;
    return (data[i] * (1 - fx) + data[i + 1] * fx) * (1 - fy) + (data[i + width] * (1 - fx) + data[i + width + 1] * fx) * fy;
  };
  // Contrast of the 5x5 alignment pattern when it is centred here.
  const contrast = (u: number, v: number) => {
    let light = 0, dark = sample(map!(u, v)) * 2;
    for (let i = -2; i <= 2; i++) {
      for (let j = -2; j <= 2; j++) {
        const ring = Math.max(Math.abs(i), Math.abs(j));
        if (ring === 1) light += sample(map!(u + i, v + j));
        else if (ring === 2) dark += sample(map!(u + i, v + j));
      }
    }
    return light / 8 - dark / 18;
  };
  // Work outward from the finders, so each pattern corrects the guess for the next one.
  const grid = alignments(size), last = grid.length - 1;
  const spots = grid.flatMap((u, i) => grid.flatMap((v, j): Point[] =>
    (i === 0 && (j === 0 || j === last)) || (i === last && j === 0) ? [] : [[u + 0.5, v + 0.5]]))
    .sort((a, b) => a[0] + a[1] - b[0] - b[1]);
  for (const [u, v] of spots) {
    let best = 0, du = 0, dv = 0;
    for (let i = -8; i <= 8; i++) {
      for (let j = -8; j <= 8; j++) {
        const score = contrast(u + i / 4, v + j / 4) - Math.hypot(i, j) * 0.15;
        if (score > best) { best = score; du = i / 4; dv = j / 4; }
      }
    }
    if (best < 18) continue;
    known.push([[u, v], map(u + du, v + dv)]);
    map = fit(known, size, scale) ?? map;
  }
  const from = map(0, 0), to = map(size, size);
  const module = Math.hypot(to[0] - from[0], to[1] - from[1]) / size / Math.SQRT2;
  const ink = new Uint8Array(size * size);
  for (let row = 0; row < size; row++) {
    for (let column = 0; column < size; column++) {
      let level = 0;
      for (const [i, j] of [[0.5, 0.5], [0.35, 0.35], [0.65, 0.35], [0.35, 0.65], [0.65, 0.65]]) level += sample(map(column + i, row + j)) / 5;
      const [x, y] = map(column + 0.5, row + 0.5);
      ink[row * size + column] = level < mean(x, y, module * 5) ? 1 : 0;
    }
  }
  // Both timing lines alternate from one finder to the next. Anything else is the wrong size.
  let right = 0;
  for (let i = 8; i < size - 8; i++) right += Number(ink[6 * size + i] === 1 - i % 2) + Number(ink[i * size + 6] === 1 - i % 2);
  return { ink, score: right / (2 * (size - 16)) };
}

/** A clean, square picture of a code found in a photo. */
function draw(ink: Uint8Array, size: number): Pixels {
  const scale = 4, width = (size + 8) * scale;
  const data = new Uint8ClampedArray(width * width * 4).fill(255);
  for (let y = 0; y < size * scale; y++) {
    for (let x = 0; x < size * scale; x++) {
      if (!ink[Math.floor(y / scale) * size + Math.floor(x / scale)]) continue;
      data.fill(0, ((y + 4 * scale) * width + x + 4 * scale) * 4, ((y + 4 * scale) * width + x + 4 * scale) * 4 + 3);
    }
  }
  return { data, width, height: width };
}

/** Flattened copies of the code in this photo, most likely first. */
export function* flatten(photo: Pixels): Generator<Pixels> {
  const { width, height } = photo;
  const gray = luminance(photo);
  const mean = neighbourhood(gray);
  const ink = binarize(gray, mean, 0.94);
  const strict = [ink];
  const inks = (index: number) => strict[index] ??= binarize(gray, mean, [0.94, 0.8, 0.66][index]);
  for (const set of corners(finders(ink, width, height))) {
    const [corner, right, below] = set;
    const u: Point = [right.x - corner.x, right.y - corner.y], v: Point = [below.x - corner.x, below.y - corner.y];
    const lengths = [Math.hypot(...u), Math.hypot(...v)];
    const unitU: Point = [u[0] / lengths[0], u[1] / lengths[0]], unitV: Point = [v[0] / lengths[1], v[1] / lengths[1]];
    const outlines = set.map(finder => {
      for (let i = 0; i < 3; i++) {
        const box = outline(inks(i), width, height, finder, unitU, unitV);
        if (box) return box;
      }
    });
    if (outlines.some(value => !value)) continue;
    // Ring widths along each side are more exact than the scanned runs, which cross a rotated ring at an angle.
    const span = (box: Point[], a: number, b: number) => Math.hypot(box[a][0] - box[b][0], box[a][1] - box[b][1]) / 7;
    const [first, second, third] = outlines as Point[][];
    const across = 2 * lengths[0] / (span(first, 0, 1) + span(second, 0, 1)) + 7;
    const down = 2 * lengths[1] / (span(first, 0, 3) + span(third, 0, 3)) + 7;
    const guess = Math.round(((across + down) / 2 - 17) / 4);
    const results = [];
    for (let version = Math.max(1, guess - 4); version <= Math.min(40, guess + 4); version++) {
      const size = version * 4 + 17;
      const pairs = [[0, 0], [size - 7, 0], [0, size - 7]].flatMap(([x, y], i) =>
        [[0, 0], [7, 0], [7, 7], [0, 7]].map(([dx, dy], j): [Point, Point] => [[x + dx, y + dy], (outlines[i] as Point[])[j]]));
      const result = read(gray, mean, size, pairs);
      if (result && result.score > 0.75) results.push({ ...result, size });
    }
    for (const { ink: modules, size } of results.sort((a, b) => b.score - a.score).slice(0, 2)) yield draw(modules, size);
  }
}
