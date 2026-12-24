import { apiJson, HttpError } from '@carrot/protocol';
import { RoadOfferError, type RoadCallbacks } from './rtc';

// Preserve the legacy browser identity used by carrot_webrtcd for ownership.
// A new document has its own tab ID, including when cloned from another tab.
const identifier = () => crypto.getRandomValues(new Uint32Array(4)).join('-');
let device: string | undefined;
let tab: string | undefined;

function deviceId() {
  const key = 'carrot_stream_device_id_v1';
  const fallback = 'carrot-device-' + identifier();
  try {
    const previous = localStorage.getItem(key) || sessionStorage.getItem('carrot_stream_client_id');
    const value = previous && /^[a-zA-Z0-9._:-]{1,128}$/.test(previous) && !/^-|-$/.test(previous)
      ? previous : fallback;
    localStorage.setItem(key, value);
    return value;
  } catch { return fallback; }
}

export const offer: RoadCallbacks['offer'] = async (sdp, attemptId, takeover, signal) => {
  device ??= deviceId();
  tab ??= 'carrot-tab-' + identifier();
  try {
    const answer = await apiJson('post', '/api/v1/drive/stream', {
      body: { sdp, device_id: device, tab_id: tab, attempt_id: attemptId, takeover },
      signal, timeoutMs: 10_000,
    });
    if (answer?.type === 'answer' && answer.attempt_id === attemptId && typeof answer.sdp === 'string'
      && answer.sdp.startsWith('v=0')) return answer.sdp;
  } catch (error) {
    if (error instanceof HttpError) {
      if (error.status === 409) throw new RoadOfferError('busy');
      if (error.status === 504 || error.kind === 'timeout') throw new RoadOfferError('timeout');
      if (error.status === 503) throw new RoadOfferError('refused');
    }
  }
  throw new RoadOfferError('failed');
};
