import type { Locale } from '@/shared/lib/shell-copy';
import { ReplayHudView } from '@/widgets/drive-workspace/ReplayHudView';
import type { ReplaySample } from './data';

const labels = {
  ko: { hud: '주행 정보', set: '설정 속도', limit: '제한 속도', gear: '기어', gap: '차간 거리 단계' },
  en: { hud: 'Driving information', set: 'Set speed', limit: 'Speed limit', gear: 'Gear', gap: 'Following gap level' },
  'zh-Hans': { hud: '行驶信息', set: '设定速度', limit: '限速', gear: '挡位', gap: '跟车距离等级' },
};

export function RecordedHud(props: {
  sample: ReplaySample;
  video: HTMLVideoElement;
  clock: string;
  locale: Locale;
}) {
  return (
    <ReplayHudView telemetry={props.sample} video={props.video} clock={props.clock}
      locale={props.locale} labels={labels[props.locale]} />
  );
}
