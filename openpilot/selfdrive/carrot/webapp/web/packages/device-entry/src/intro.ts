import { apiJson, HttpError, supportsFeature, type Capabilities, type IntroState } from '@carrot/protocol';
import { discover } from './discovery';

export const canReadIntro = (caps: Capabilities) => supportsFeature(caps, 'intro_state');
export const canApplyIntro = (caps: Capabilities) => supportsFeature(caps, 'complete_intro');

export async function readIntro(signal?: AbortSignal): Promise<IntroState> {
  const state = await apiJson('get', '/api/v1/intro/state', { signal });
  if (!state || typeof state.completed !== 'boolean' || typeof state.should_show !== 'boolean'
    || !Number.isSafeInteger(state.completed_at) || typeof state.reason !== 'string'
    || typeof state.revision !== 'string' || !state.revision) throw new HttpError('invalid');
  return state;
}

// Only a plain home visit may start the wizard. Explicit links always win.
export async function homeEntry() {
  const caps = await discover();
  if (typeof caps !== 'string' && canReadIntro(caps) && canApplyIntro(caps)) {
    try {
      const state = await readIntro();
      if (state.should_show && !state.completed) {
        location.replace('/intro');
        return null;
      }
    } catch { /* Preserve normal navigation if the device cannot report setup state. */ }
  }
  return caps;
}
