type OfferFailure = 'busy' | 'refused' | 'timeout' | 'failed';
type Failure = OfferFailure | 'stalled' | 'unsupported';
export type RoadStatus = 'idle' | 'connecting' | 'live' | 'retrying' | Failure;

export class RoadOfferError extends Error {
  readonly reason: OfferFailure;
  constructor(reason: OfferFailure) {
    super(reason);
    this.reason = reason;
  }
}

export interface RoadCallbacks {
  offer(sdp: string, attemptId: string, takeover: boolean, signal: AbortSignal): Promise<string>;
  status(state: RoadStatus): void;
  mapping(frameId: number, rtpTimestamp: number): void;
  frame(rtpTimestamp: number | undefined): void;
}

const retryDelays = [350, 700, 1400];
const negotiationMs = 12_000;
const firstFrameMs = 6_000;
const stallMs = 4_000;

// One SDP exchange, no trickle ICE. Bound the wait for local candidates on LAN.
function gather(peer: RTCPeerConnection, signal: AbortSignal) {
  if (peer.iceGatheringState === 'complete') return;
  return new Promise<void>(resolve => {
    function done() {
      clearTimeout(timer);
      peer.onicegatheringstatechange = null;
      signal.removeEventListener('abort', done);
      resolve();
    }
    const timer = setTimeout(done, 700);
    signal.addEventListener('abort', done);
    peer.onicegatheringstatechange = () => {
      if (peer.iceGatheringState === 'complete') done();
    };
  });
}

function playTrack(video: HTMLVideoElement, track: MediaStreamTrack, signal: AbortSignal,
  failed: () => void, frame: RoadCallbacks['frame']) {
  const stream = new MediaStream([track]);
  signal.addEventListener('abort', () => {
    track.onended = null;
    track.stop();
    if (video.srcObject === stream) {
      video.pause();
      video.srcObject = null;
    }
  });
  track.onended = failed;
  video.muted = true;
  video.playsInline = true;
  video.srcObject = stream;
  video.play().catch(failed);

  if (typeof video.requestVideoFrameCallback === 'function') {
    const presented: VideoFrameRequestCallback = (_, metadata) => {
      if (signal.aborted) return;
      id = video.requestVideoFrameCallback(presented);
      frame(metadata.rtpTimestamp);
    };
    let id = video.requestVideoFrameCallback(presented);
    signal.addEventListener('abort', () => video.cancelVideoFrameCallback(id));
    return;
  }

  // Older WebViews can play without an RTP clock. Never infer a HUD timestamp.
  let previous = 0;
  const progress = () => {
    if (signal.aborted || video.paused || video.readyState < 2 || !video.videoWidth) return;
    const quality = video.getVideoPlaybackQuality?.();
    const position = quality?.totalVideoFrames ? quality.totalVideoFrames - quality.droppedVideoFrames : video.currentTime;
    if (position > previous) frame(undefined);
    previous = position;
  };
  video.addEventListener('timeupdate', progress);
  signal.addEventListener('abort', () => video.removeEventListener('timeupdate', progress));
}

export function createRoadSession(video: HTMLVideoElement, callbacks: RoadCallbacks) {
  let active: AbortController | undefined;
  let retry: ReturnType<typeof setTimeout> | undefined;

  function release() {
    clearTimeout(retry);
    active?.abort();
    active = undefined;
  }

  async function connect(attempt: number, takeover: boolean) {
    release();
    if (typeof RTCPeerConnection === 'undefined') return callbacks.status('unsupported');
    active = new AbortController();
    const { signal } = active;
    function fail(reason: Failure) {
      if (signal.aborted) return;
      release();
      if (reason === 'busy' || reason === 'unsupported' || attempt >= retryDelays.length) {
        return callbacks.status(reason);
      }
      // Takeover belongs only to the individual request the user authorized.
      retry = setTimeout(() => void connect(attempt + 1, false), retryDelays[attempt]);
      callbacks.status('retrying');
    }

    callbacks.status('connecting');
    if (signal.aborted) return;
    let deadline = setTimeout(() => fail('timeout'), negotiationMs);
    signal.addEventListener('abort', () => clearTimeout(deadline));
    try {
      const peer = new RTCPeerConnection({ iceServers: [] });
      signal.addEventListener('abort', () => {
        peer.ontrack = peer.onconnectionstatechange = peer.oniceconnectionstatechange = null;
        peer.close();
      });
      const check = () => {
        if ([peer.connectionState, peer.iceConnectionState].some(state => state === 'failed' || state === 'closed')) {
          fail('failed');
        }
      };
      peer.onconnectionstatechange = peer.oniceconnectionstatechange = check;

      const data = peer.createDataChannel('data', { ordered: false, maxRetransmits: 0 });
      signal.addEventListener('abort', () => {
        data.onmessage = null;
        data.close();
      });
      data.binaryType = 'arraybuffer';
      data.onmessage = ({ data }) => {
        if (signal.aborted || !(data instanceof ArrayBuffer) || data.byteLength !== 12) return;
        const packet = new DataView(data);
        if (packet.getUint32(0) === 0x43564631) { // CVF1, network byte order
          callbacks.mapping(packet.getUint32(4), packet.getUint32(8));
        }
      };

      peer.addTransceiver('video', { direction: 'recvonly' });
      let attached = false;
      peer.ontrack = ({ track }) => {
        if (signal.aborted || track.kind !== 'video' || attached) return track.stop();
        attached = true;
        let live = false;
        playTrack(video, track, signal, () => fail('failed'), timestamp => {
          clearTimeout(deadline);
          deadline = setTimeout(() => fail('stalled'), stallMs);
          if (!live) {
            live = true;
            callbacks.status('live');
          }
          if (!signal.aborted) callbacks.frame(timestamp);
        });
      };

      const offer = await peer.createOffer();
      if (signal.aborted) return;
      // The device encodes only H.264. Check before requesting a handoff.
      const videoSection = offer.sdp?.split(/^m=/m).find(section => section.startsWith('video '));
      if (!videoSection || !/^a=rtpmap:\d+ H264\/90000\s*$/im.test(videoSection)) return fail('unsupported');
      await peer.setLocalDescription(offer);
      if (signal.aborted) return;
      await gather(peer, signal);
      if (signal.aborted) return;
      const sdp = peer.localDescription?.sdp;
      if (!sdp) return fail('failed');
      const id = crypto.randomUUID?.() ?? crypto.getRandomValues(new Uint32Array(4)).join('-');
      const answer = await callbacks.offer(sdp, id, takeover, signal);
      if (signal.aborted) return;
      clearTimeout(deadline);
      deadline = setTimeout(() => fail('timeout'), firstFrameMs);
      await peer.setRemoteDescription({ type: 'answer', sdp: answer });
    } catch (error) {
      fail(error instanceof RoadOfferError ? error.reason : 'failed');
    }
  }

  return {
    start(takeover = false) { void connect(0, takeover === true); },
    stop() {
      release();
      callbacks.status('idle');
    },
  };
}
