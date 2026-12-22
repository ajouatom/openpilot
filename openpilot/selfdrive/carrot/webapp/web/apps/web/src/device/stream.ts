import { createEffect, createMemo, createSignal } from 'solid-js';
import { connectStream, supportsFeature, type Capabilities, type StreamState, type StreamTopic } from '@carrot/protocol';

export type DeviceStream = () => StreamState | null | undefined;
type Subscription = { build: string; jobs: boolean; device: boolean; drive: boolean; frames: boolean };

/** One owner for the tab. Only a new build or a change of topics needs a new socket. */
export function createDeviceStream(features: () => Capabilities | undefined, system: () => boolean, driving: () => boolean): DeviceStream {
  const subscription = createMemo<Subscription | undefined>(previous => {
    const caps = features();
    if (!caps || !supportsFeature(caps, 'stream') || typeof WebSocket === 'undefined') return;
    const jobs = supportsFeature(caps, 'list_jobs');
    const device = supportsFeature(caps, 'system_status') && system();
    const drive = driving();
    const frames = drive && supportsFeature(caps, 'create_drive_stream');
    if (!jobs && !device && !drive) return;
    const build = caps.server_build_id;
    if (previous?.build === build && previous.jobs === jobs && previous.device === device
      && previous.drive === drive && previous.frames === frames) return previous;
    return { build, jobs, device, drive, frames };
  });
  const [latest, setLatest] = createSignal<{ source: Subscription; state: StreamState | null }>();

  createEffect(subscription, source => {
    setLatest(undefined);
    if (!source) return;
    const topics: StreamTopic[] = [];
    if (source.jobs) topics.push('jobs');
    if (source.device) topics.push('deviceState');
    if (source.drive) topics.push('carState', 'controlsState');
    if (source.frames) topics.push('roadCameraState', 'liveCalibration');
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
