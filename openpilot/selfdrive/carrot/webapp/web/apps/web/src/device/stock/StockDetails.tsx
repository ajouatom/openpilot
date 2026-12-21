import { createSignal, Show } from 'solid-js';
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

export function StockDetails(props: { data: StockSnapshot; t: Labels }) {
  const [guide, showGuide] = createSignal(false);
  const [status, showStatus] = createSignal(false);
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
          {trigger(props.t.dvGuide, () => showGuide(true))}
          <Show when={guide()}>
            <TrainingGuide load={guidePageBlob} loading={props.t.loading} pages={props.data.guide_pages}
              t={props.t} close={() => showGuide(false)} />
          </Show>
        </li>
      </Show>
      <Show when={props.data.calibration} fallback={
        <Row label={props.t.dvCalibration}><span class="system-row__side">{props.t.unavailable}</span></Row>
      }>{data =>
        <li>
          {trigger(props.t.dvCalibration, () => showStatus(true))}
          <Show when={status()}>
            <Dialog open title={props.t.dvCalibration} closeLabel={props.t.close} onClose={() => showStatus(false)}>
              <p>{calibrationStatus(data(), props.t)}</p>
              <Show when={data().pitch != null}><p>{props.t.pitch} {data().pitch!.toFixed(1)}°</p></Show>
              <Show when={data().yaw != null}><p>{props.t.yaw} {data().yaw!.toFixed(1)}°</p></Show>
            </Dialog>
          </Show>
        </li>
      }</Show>
    </>
  );
}
