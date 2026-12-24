import { count, object, text } from './guards.ts';
import { exchange, HttpError, readBlob, readBytes } from './http.ts';

// The diagnostic service predates /api/v1. Keep its wire names and error bodies here.
type Side = 'left' | 'right';
type SideResult = { valid: boolean; active: boolean; confidence: number; updatedMonoTimeNanos: number };
type Inference = { latencyMs: number; threadCpuMs: number; fps: number; count: number; lastAgeSeconds: number | null };
export type VisionPoint = [number, number];
export type VisionConfig = { width: number; height: number; poly_left: VisionPoint[]; poly_right: VisionPoint[] };
export type VisionSettings = {
  threshold: number;
  smoothingSeconds: number;
  baseIntervalSeconds: number;
  laneThreshold: number;
  laneIntervalSeconds: number;
};
export type VisionStatus = Pick<VisionSettings, 'threshold' | 'smoothingSeconds' | 'baseIntervalSeconds'> & {
  bsdEnabled: boolean;
  standalone: boolean;
  integrated: boolean;
  model: { path: string; loaded: boolean; error: string };
  configured: boolean;
  configuredSides: Side[];
  gate: {
    active: boolean;
    side: Side | '';
    eligibleSides: Side[];
    reason: string;
    laneWidth: number;
    laneWidths: Record<Side, number>;
  };
  camera: { available: boolean; error: string; lastFrameAgeSeconds: number | null };
  imageSide: Record<Side, SideResult>;
  vehicleSide: Record<Side, SideResult>;
  inference: Inference & { updatedMonoTimeNanos: number };
  lastInferenceAgeSeconds: number | null;
  lane: {
    enabled: boolean;
    loaded: boolean;
    error: string;
    threshold: number;
    intervalSeconds: number;
    cameraAvailable: boolean;
    cameraError: string;
    lastFrameAgeSeconds: number | null;
    resultFresh: boolean;
    result: {
      leftLine: number;
      rightLine: number;
      leftConf: number;
      rightConf: number;
      candidatesCount: number;
      valid: boolean;
      error: string;
      updatedMonoTimeNanos: number;
    };
    inference: Inference;
  };
};

function inRange(value: unknown, min = 0, max = Number.MAX_VALUE): value is number {
  return typeof value === 'number' && value >= min && value <= max;
}

function polygon(value: unknown, width: number, height: number): value is VisionPoint[] {
  return Array.isArray(value) && (value.length === 0 || inRange(value.length, 3, 64))
    && value.every(p => Array.isArray(p) && p.length === 2 && count(p[0]) && p[0] < width && count(p[1]) && p[1] < height);
}

function isConfig(value: unknown): value is VisionConfig {
  return object(value) && count(value.width) && inRange(value.width, 1, 8192)
    && count(value.height) && inRange(value.height, 1, 8192)
    && polygon(value.poly_left, value.width, value.height) && polygon(value.poly_right, value.width, value.height)
    && value.poly_left.length + value.poly_right.length > 0;
}

function sides(value: unknown) {
  return Array.isArray(value) && value.length <= 2 && value.every(s => s === 'left' || s === 'right')
    && new Set(value).size === value.length;
}

function age(value: unknown) {
  return value === null || inRange(value);
}

function timestamp(value: unknown) {
  // Monotonic nanoseconds can exceed JS safe integer precision on a long-running device.
  return inRange(value) && Number.isInteger(value);
}

function sideResult(value: unknown) {
  return object(value) && typeof value.valid === 'boolean' && typeof value.active === 'boolean'
    && inRange(value.confidence, 0, 1) && timestamp(value.updatedMonoTimeNanos);
}

function inference(value: unknown) {
  return object(value) && inRange(value.latencyMs) && inRange(value.threadCpuMs)
    && inRange(value.fps) && count(value.count) && age(value.lastAgeSeconds);
}

function line(value: unknown) {
  return value === -1 || value === 0 || value === 1;
}

function laneStatus(value: unknown) {
  if (!object(value) || !object(value.result)) return false;
  const { result } = value;
  return typeof value.enabled === 'boolean' && typeof value.loaded === 'boolean' && typeof value.error === 'string'
    && inRange(value.threshold, 0, 1) && inRange(value.intervalSeconds, 0.05, 2)
    && typeof value.cameraAvailable === 'boolean' && typeof value.cameraError === 'string'
    && age(value.lastFrameAgeSeconds) && typeof value.resultFresh === 'boolean' && inference(value.inference)
    && line(result.leftLine) && line(result.rightLine) && inRange(result.leftConf, 0, 1) && inRange(result.rightConf, 0, 1)
    && count(result.candidatesCount) && typeof result.valid === 'boolean' && typeof result.error === 'string'
    && timestamp(result.updatedMonoTimeNanos);
}

function isStatus(value: unknown): value is VisionStatus {
  if (!object(value)) return false;
  const { model, gate, camera, imageSide, vehicleSide } = value;
  return typeof value.bsdEnabled === 'boolean' && typeof value.standalone === 'boolean' && typeof value.integrated === 'boolean'
    && object(model) && typeof model.path === 'string' && typeof model.loaded === 'boolean' && typeof model.error === 'string'
    && typeof value.configured === 'boolean' && sides(value.configuredSides)
    && object(gate) && typeof gate.active === 'boolean' && (gate.side === '' || gate.side === 'left' || gate.side === 'right')
    && sides(gate.eligibleSides) && typeof gate.reason === 'string' && Number.isFinite(gate.laneWidth)
    && object(gate.laneWidths) && Number.isFinite(gate.laneWidths.left) && Number.isFinite(gate.laneWidths.right)
    && inRange(value.threshold, 0, 1) && inRange(value.smoothingSeconds, 0.1, 0.5) && inRange(value.baseIntervalSeconds, 0.05, 1)
    && object(camera) && typeof camera.available === 'boolean' && typeof camera.error === 'string' && age(camera.lastFrameAgeSeconds)
    && object(imageSide) && sideResult(imageSide.left) && sideResult(imageSide.right)
    && object(vehicleSide) && sideResult(vehicleSide.left) && sideResult(vehicleSide.right)
    && object(value.inference) && inference(value.inference) && timestamp(value.inference.updatedMonoTimeNanos)
    && age(value.lastInferenceAgeSeconds) && laneStatus(value.lane);
}

class VisionUnavailable extends HttpError {
  readonly reason: 'frame' | 'unavailable';

  constructor(reason: 'frame' | 'unavailable') {
    super('http', 503);
    this.reason = reason;
  }
}

export function visionFailure(error: unknown): 'cancelled' | 'unavailable' | 'timeout' | 'invalid' | 'frame' | 'rejected' | 'network' {
  if (error instanceof VisionUnavailable) return error.reason;
  if (!(error instanceof HttpError)) return 'network';
  return error.kind === 'http' ? 'rejected' : error.kind;
}

const maxBytes = 4 * 1024 * 1024;
const jpeg = { mime: 'image/jpeg', maxBytes, signature: [0xff, 0xd8, 0xff], trailer: [0xff, 0xd9] };
// Allow the relay's five-second deadline to report its own failure first.
const timeoutMs = 7000;

async function json(response: Response, mime: string | undefined, signal: AbortSignal): Promise<unknown> {
  const length = response.headers.has('content-encoding') ? null : response.headers.get('content-length');
  if (mime !== 'application/json' || (length !== null && (!/^\d+$/.test(length) || !inRange(Number(length), 1, maxBytes))))
    throw new HttpError('invalid', response.status);
  const bytes = await readBytes(response, signal, length === null ? maxBytes : Number(length));
  if (length !== null && bytes.length !== Number(length)) throw new HttpError('invalid', response.status);
  return JSON.parse(new TextDecoder().decode(bytes));
}

async function checkStatus(response: Response, mime: string | undefined, signal: AbortSignal, snapshot: boolean) {
  const { status } = response;
  if (status === 200) return;
  if (status >= 400 && status < 500) throw new HttpError('http', status);
  const error = await json(response, mime, signal);
  if (object(error)) {
    if (status === 504 && error.code === 'vision_timeout') throw new HttpError('timeout', status);
    if (status === 503 && error.code === 'vision_unavailable') throw new VisionUnavailable('unavailable');
    if (status === 503 && snapshot && !('code' in error) && text(error.error)) throw new VisionUnavailable('frame');
  }
  // Includes vision_bad_response (502) and unknown proxy envelopes.
  throw new HttpError('invalid', status);
}

function request<T>(method: 'get' | 'post' | 'delete', endpoint: 'status' | 'settings' | 'config',
  signal: AbortSignal, valid: (value: unknown) => value is T, body?: VisionConfig | Partial<VisionSettings>) {
  const url = new URL(`/xiaoge/api/${endpoint}`, location.origin);
  return exchange(method, url, { signal, timeoutMs, body }, async (response, mime, active) => {
    await checkStatus(response, mime, active, false);
    const value = await json(response, mime, active);
    if (!valid(value)) throw new HttpError('invalid', response.status);
    return value;
  });
}

export function visionStatus(signal: AbortSignal) {
  return request('get', 'status', signal, isStatus);
}

export async function visionConfig(signal: AbortSignal): Promise<VisionConfig | null> {
  const value = await request('get', 'config', signal, (v): v is VisionConfig | Record<string, never> =>
    isConfig(v) || (object(v) && Object.keys(v).length === 0));
  return isConfig(value) ? value : null;
}

export async function visionSnapshot(stream: 'wide' | 'road', signal: AbortSignal) {
  if (stream !== 'wide' && stream !== 'road') throw new HttpError('invalid');
  const url = new URL('/xiaoge/api/snapshot', location.origin);
  url.searchParams.set('stream', stream);
  return exchange('get', url, { signal, timeoutMs }, async (response, mime, active) => {
    await checkStatus(response, mime, active, true);
    return readBlob(response, mime, active, jpeg);
  });
}

export async function saveVisionConfig(config: VisionConfig, signal: AbortSignal) {
  if (!isConfig(config)) throw new HttpError('invalid');
  const { width, height, poly_left, poly_right } = config;
  return request('post', 'config', signal, isConfig, { width, height, poly_left, poly_right });
}

export async function clearVisionConfig(signal: AbortSignal): Promise<void> {
  await request('delete', 'config', signal, (v): v is { success: true } => object(v) && v.success === true);
}

export async function saveVisionSettings(settings: Partial<VisionSettings>, signal: AbortSignal) {
  const body: Partial<VisionSettings> = {};
  for (const key of ['threshold', 'smoothingSeconds', 'baseIntervalSeconds', 'laneThreshold', 'laneIntervalSeconds'] as const) {
    const value = settings[key];
    if (value === undefined) continue;
    if (!Number.isFinite(value)) throw new HttpError('invalid');
    body[key] = value;
  }
  if (!Object.keys(body).length) throw new HttpError('invalid');
  return request('post', 'settings', signal, isStatus, body);
}
