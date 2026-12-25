import { createEffect, createMemo, createSignal } from 'solid-js';
import { connectStream, supportsFeature, type Capabilities, type StreamState, type StreamTopic } from '@carrot/protocol';

export type DeviceStream = () => StreamState | null | undefined;
type Subscription = { build: string; topics: StreamTopic[] };

/** One owner for the tab. Only a new build or a change of topics needs a new socket. */
export function createDeviceStream(features: () => Capabilities | undefined, system: () => boolean,
  driving: () => boolean, soundEnabled: () => boolean, mounting: () => boolean): DeviceStream {
  const subscription = createMemo<Subscription | undefined>(previous => {
    const caps = features();
    if (!caps || !supportsFeature(caps, 'stream') || typeof WebSocket === 'undefined') return;
    const topics: StreamTopic[] = [];
    if (supportsFeature(caps, 'list_jobs')) topics.push('jobs');
    if (supportsFeature(caps, 'system_status') && system()) topics.push('deviceState');
    if (driving()) {
      topics.push('carState', 'controlsState');
      if (supportsFeature(caps, 'road_video') || supportsFeature(caps, 'create_drive_stream')) topics.push('roadCameraState', 'liveCalibration',
        // Road overlay and cluster readings drawn over the front video.
        'modelV2', 'radarState', 'carControl', 'longitudinalPlan', 'selfdriveState', 'carrotMan', 'deviceState');
    }
    // The lean of the device, what it learned while driving, and what decides its limits.
    if (mounting()) topics.push('accelerometer', 'liveCalibration', 'carState', 'roadCameraState', 'deviceState');
    // Recorder state belongs to the shell. Audio is opt-in, including outside Drive.
    if (supportsFeature(caps, 'request_recording')) topics.push('uiDebug');
    if (supportsFeature(caps, 'read_sound_config') && supportsFeature(caps, 'read_sound_asset') && soundEnabled()) {
      for (const topic of ['selfdriveState', 'carrotMan'] as const) if (!topics.includes(topic)) topics.push(topic);
    }
    if (!topics.length) return;
    const build = caps.server_build_id;
    if (previous?.build === build && previous.topics.length === topics.length
      && topics.every((topic, i) => previous.topics[i] === topic)) return previous;
    return { build, topics };
  });
  const [latest, setLatest] = createSignal<{ source: Subscription; state: StreamState | null }>();

  createEffect(subscription, source => {
    setLatest(undefined);
    if (!source) return;
    const { topics } = source;
    let pending = true;
    const stop = connectStream(state => {
      // A hello is not a snapshot. Once connected, a gap clears every consumer.
      if (pending && state?.seq === null) return;
      pending = false;
      setLatest({ source, state: state?.seq === null ? null : state });
      if (state && !topics.some(topic => state.hello.supported_features.includes(topic))) stop();
    }, topics, source.build);
    return stop;
  });

  return () => {
    const update = latest();
    return update && update.source === subscription() ? update.state : undefined;
  };
}
