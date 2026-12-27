import { apiBlob, apiJson, HttpError } from './http.ts';
import { count, object } from './guards.ts';

const soundName = (name: unknown): name is string =>
  typeof name === 'string' && /^[a-z0-9_-]+\.[a-z0-9_-]+\.wav$/.test(name);
const level = (n: unknown) => typeof n === 'number' && n >= 0 && n <= 2;

export async function readSoundConfig(signal: AbortSignal) {
  const config = await apiJson('get', '/api/v1/drive/sound', { signal });
  if (!object(config) || !level(config.volume) || !level(config.engage_volume)
    || !Array.isArray(config.clips) || !config.clips.length || config.clips.length > 255
    || !config.clips.every(clip => object(clip) && count(clip.alert) && clip.alert > 0 && clip.alert <= 255
      && soundName(clip.asset) && typeof clip.once === 'boolean' && typeof clip.engage_volume === 'boolean')
    || new Set(config.clips.map(clip => clip.alert)).size !== config.clips.length) throw new HttpError('invalid');
  return config;
}

export async function readSoundAsset(asset: string, signal: AbortSignal) {
  if (!soundName(asset)) throw new HttpError('invalid');
  return apiBlob('/api/v1/drive/sound/{asset}', { path: { asset }, signal });
}

export async function requestRecording(enabled: boolean, signal: AbortSignal) {
  const receipt = await apiJson('patch', '/api/v1/drive/recording', { body: { enabled }, signal });
  if (receipt?.requested !== enabled) throw new HttpError('invalid');
  return receipt;
}
