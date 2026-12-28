import { createSignal, For, Show } from 'solid-js';
import declaration from '@artwork/offroad/fcc.html?raw';
import { guidePageBlob, supportsFeature, type Capabilities, type StockSnapshot } from '@carrot/protocol';
import { Dialog, IconChevronRight } from '@carrot/ui';
import { TrainingGuide } from '@/shared/ui/training-guide';
import type { Locale } from '@/shared/lib/shell-copy';
import { DriverCamera } from './DriverCamera';
import { GpsSpeedState } from './GpsSpeedState';
import type { Labels } from './labels';
import { Pairing } from './Pairing';

type Calibration = NonNullable<StockSnapshot['calibration']>;

function calibration(data: Calibration | null | undefined, t: Labels) {
  switch (data?.status) {
    case 'uncalibrated': case 'recalibrating': return t[data.status];
    case 'invalid': return t.invalidCalibration;
    case 'calibrated': {
      const angles = ([['pitch', data.pitch], ['yaw', data.yaw]] as const)
        .flatMap(([key, angle]) => angle == null ? [] : t[key] + ' ' + angle.toFixed(1) + '°');
      return angles.length ? t.calibrated + ' (' + angles.join(', ') + ')' : t.calibrated;
    }
    default: return t.unavailable;
  }
}

// Keep the vendor's English text, including report and contact lines outside
// paragraph tags. Use only our own elements, never the document's HTML.
function RegulatoryText() {
  const { body } = new DOMParser().parseFromString(declaration, 'text/html');
  const blocks = Array.from(body.childNodes, node => ({
    tag: node.nodeName, text: node.textContent?.trim(),
  })).filter(block => block.text);
  return (
    <article class="stock-document" lang="en">
      <For each={blocks}>{block => {
        switch (block.tag) {
          case 'H2': return <h3>{block.text}</h3>;
          case 'H3': return <h4>{block.text}</h4>;
          case 'H5': return <h5>{block.text}</h5>;
          default: return <p>{block.text}</p>;
        }
      }}</For>
    </article>
  );
}

export function StockDetails(props: { data: StockSnapshot; t: Labels; locale: Locale; features: Capabilities | undefined }) {
  const [detail, show] = createSignal<'guide' | 'status' | 'regulatory' | 'pair' | 'camera'>();
  // The bundled declaration covers this device only.
  const certified = () => props.data.identity.DeviceType?.trim().toLowerCase() === 'tici';
  const trigger = (title: string, open: () => void, feature?: 'pair_device' | 'driver_camera') => (
    <button type="button" class="system-row system-row--button" aria-haspopup="dialog"
      disabled={feature !== undefined && !supportsFeature(props.features, feature)} onClick={open}>
      <span class="system-row__copy"><strong class="system-row__title">{title}</strong></span>
      <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
    </button>
  );
  return (
    <>
      <Show when={props.data.guide_pages > 0}>
        <li>
          {trigger(props.t.dvGuide, () => show('guide'))}
          <Show when={detail() === 'guide'}>
            <TrainingGuide load={guidePageBlob} loading={props.t.loading} pages={props.data.guide_pages}
              t={props.t} close={() => show(undefined)} />
          </Show>
        </li>
      </Show>
      <li>
        {trigger(props.t.dvCalibration, () => show('status'))}
        <Show when={detail() === 'status'}>
          <Dialog open title={props.t.dvCalibration} closeLabel={props.t.close} onClose={() => show(undefined)}>
            <p>{calibration(props.data.calibration, props.t)}</p>
            <GpsSpeedState locale={props.locale} />
          </Dialog>
        </Show>
      </li>
      <li>
        {trigger(props.t.dvRegulatory, () => show('regulatory'))}
        <Show when={detail() === 'regulatory'}>
          <Dialog open focusableBody={certified()} title={props.t.dvRegulatory} closeLabel={props.t.close} onClose={() => show(undefined)}>
            <Show when={certified()} fallback={<p>{props.t.noDocument}</p>}><RegulatoryText /></Show>
          </Dialog>
        </Show>
      </li>
      <li data-device-action="pair">
        {trigger(props.t.dvPair, () => show('pair'), 'pair_device')}
        <Show when={detail() === 'pair'}><Pairing t={props.t} close={() => show(undefined)} /></Show>
      </li>
      <li data-device-action="camera">
        {trigger(props.t.dvCamera, () => show('camera'), 'driver_camera')}
        <Show when={detail() === 'camera'}><DriverCamera t={props.t} locale={props.locale} close={() => show(undefined)} /></Show>
      </li>
    </>
  );
}
