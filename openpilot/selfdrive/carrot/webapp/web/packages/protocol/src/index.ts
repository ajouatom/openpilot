import { protocolVersion, type components, type operations } from './schema.ts';

export { protocolVersion };
export { sessionFetch, updatePreferences, type SessionCredentials } from './session.ts';
export type { operations, paths } from './schema.ts';
export type SessionInfo = components['schemas']['SessionInfo'];
export type WebPreferences = components['schemas']['WebPreferences'];
export type WebPreferencesPatch = components['schemas']['WebPreferencesPatch'];
export type Job = components['schemas']['Job'];
export type JobSnapshot = components['schemas']['JobSnapshot'];
export type Health = components['schemas']['Health'];
export type Capabilities = components['schemas']['Capabilities'];
export type ApiError = components['schemas']['ApiError'];
export type ApplyResult = components['schemas']['ApplyResult'];
export type ErrorCode = components['schemas']['ErrorCode'];

// Untrusted or incompatible discovery data must not enable controls.
export function supportsFeature(input: unknown, feature: keyof operations): boolean {
  if (!input || typeof input !== 'object') return false;
  const meta = input as Partial<Capabilities>;
  const features = meta.supported_features;
  return meta.protocol_version === protocolVersion
    && typeof meta.server_build_id === 'string' && meta.server_build_id.trim().length > 0
    && Array.isArray(features) && features.every(name => typeof name === 'string')
    && features.includes(feature);
}
