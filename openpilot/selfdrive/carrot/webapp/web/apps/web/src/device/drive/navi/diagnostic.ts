import { apiJson } from '@carrot/protocol';

type Playback = { map: boolean; playing: boolean; socket: number; retries: number };

// No route, viewer identifiers, URLs, user agent or browser error messages.
// A stalled diagnostic must never delay playback or build a retry queue.
export function reportPlayback(video: HTMLVideoElement, current: () => Playback) {
  const lifetime = new AbortController();
  const { signal } = lifetime;
  let pending = false;
  async function sample() {
    if (pending || signal.aborted || document.hidden) return;
    pending = true;
    try {
      const { map, playing, socket, retries } = current();
      const quality = video.getVideoPlaybackQuality?.();
      await apiJson('post', '/api/v1/navi/client-diagnostic', {
        signal, timeoutMs: 1500,
        body: {
          decoderMode: map ? 'mse' : '',
          mediaPipeline: map ? 'server-fmp4' : 'image',
          presentationMode: map ? 'video' : 'image',
          mediaSocketState: socket,
          mediaRetries: retries,
          mse: {
            hasFrame: playing, videoVisible: playing, paused: video.paused,
            currentTime: Number.isFinite(video.currentTime) ? Number(video.currentTime.toFixed(3)) : null,
            videoWidth: video.videoWidth, videoHeight: video.videoHeight,
            readyStateCode: video.readyState, networkStateCode: video.networkState, errorCode: video.error?.code ?? 0,
            totalVideoFrames: quality?.totalVideoFrames ?? null, droppedVideoFrames: quality?.droppedVideoFrames ?? null,
          },
        },
      });
    } catch {
      // Transient, best-effort samples. The next tick takes a new reading.
    } finally {
      pending = false;
    }
  }
  const timer = setInterval(sample, 2000);
  return () => {
    clearInterval(timer);
    lifetime.abort();
  };
}
