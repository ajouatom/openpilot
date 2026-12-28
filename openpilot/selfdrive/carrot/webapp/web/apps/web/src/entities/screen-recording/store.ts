import { createSignal } from 'solid-js';
import { recordingGateway, SCREEN_RECORDING_STORAGE_KEY } from './api';

const [recording, setRecordingSignal] = createSignal(recordingGateway.loadRecording());
const [recordingPending, setRecordingPending] = createSignal(false);

const [recordingFailure, setRecordingFailure] = createSignal<'start' | 'stop' | null>(null);

export { recording, recordingPending, recordingFailure };

export function clearRecordingFailure(): void {
  setRecordingFailure(null);
}

// The app bar consumes this singleton even when Drive is unmounted.
if (typeof window !== 'undefined') {
  window.addEventListener('storage', (event) => {
    if (event.key !== null && event.key !== SCREEN_RECORDING_STORAGE_KEY) return;
    setRecordingSignal(recordingGateway.loadRecording());
    clearRecordingFailure();
  });
}

export async function toggleRecording(): Promise<void> {
  if (recordingPending()) return;
  const next = !recording();
  clearRecordingFailure();
  setRecordingPending(true);
  try {
    await recordingGateway.setRecording(next);
    setRecordingSignal(next);
  } catch {
    setRecordingFailure(next ? 'start' : 'stop');
  } finally {
    setRecordingPending(false);
  }
}
