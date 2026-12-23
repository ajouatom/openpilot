import { createSignal, For, Show } from 'solid-js';
import declaration from '@artwork/offroad/fcc.html?raw';
import { guidePageBlob, type StockSnapshot } from '@carrot/protocol';
import { Dialog, IconChevronRight } from '@carrot/ui';
import { PreferenceRow as Row } from '@/shared/ui/preference-row';
import { TrainingGuide } from '@/shared/ui/training-guide';
import type { Labels } from './labels';

type Calibration = NonNullable<StockSnapshot['calibration']>;

function calibrationStatus(data: Calibration, t: Labels) {
  switch (data.status) {
    case 'uncalibrated': case 'calibrated': case 'recalibrating': return t[data.status];
    case 'invalid': return t.invalidCalibration;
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

export function StockDetails(props: { data: StockSnapshot; t: Labels }) {
  const [detail, show] = createSignal<'guide' | 'status' | 'regulatory'>();
  const trigger = (title: string, open: () => void) => (
    <button type="button" class="system-row system-row--button" aria-haspopup="dialog" onClick={open}>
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
      <Show when={props.data.calibration} fallback={
        <Row label={props.t.dvCalibration}><span class="system-row__side">{props.t.unavailable}</span></Row>
      }>{data =>
        <li>
          {trigger(props.t.dvCalibration, () => show('status'))}
          <Show when={detail() === 'status'}>
            <Dialog open title={props.t.dvCalibration} closeLabel={props.t.close} onClose={() => show(undefined)}>
              <p>{calibrationStatus(data(), props.t)}</p>
              <Show when={data().pitch != null}><p>{props.t.pitch} {data().pitch!.toFixed(1)}°</p></Show>
              <Show when={data().yaw != null}><p>{props.t.yaw} {data().yaw!.toFixed(1)}°</p></Show>
            </Dialog>
          </Show>
        </li>
      }</Show>
      <Show when={props.data.identity.DeviceType?.trim().toLowerCase() === 'tici'}>
        <li>
          {trigger(props.t.dvRegulatory, () => show('regulatory'))}
          <Show when={detail() === 'regulatory'}>
            <Dialog open focusableBody title={props.t.dvRegulatory} closeLabel={props.t.close} onClose={() => show(undefined)}>
              <RegulatoryText />
            </Dialog>
          </Show>
        </li>
      </Show>
    </>
  );
}
