import type { Locale } from '@/shared/lib/shell-copy';

/** What GpsSpeedCalib has learned, as the installed server reads it. */
export type GpsSpeed = {
  enabled: boolean; ratio: number; samples: number; min_samples: number; p10: number | null; p90: number | null;
};

const ko = {
  title: 'GPS 실제 속도 보정', guide: '학습 가이드',
  learned: (n: string) => `상태: 학습됨 · 샘플 ${n}개`,
  learning: (n: string, need: string) => `상태: 학습 중 · 샘플 ${n} / ${need}개`,
  error: (percent: string, ratio: string) => `바퀴 속도 오차: ${percent}% (실제 = 바퀴 × ${ratio})`,
  spread: (p10: string, p90: string) => `학습 분포 p10~p90: ${p10} ~ ${p90}`,
  applied: (on: boolean) => `표시·카메라 적용: ${on ? '켜짐' : '꺼짐'} (Joongyu Lab › 크루즈·속도 › GPS 실제 속도 보정)`,
  rules: (need: string) => [
    'GPS가 잘 잡히는 곳(정확도 5 m 이내), 36 km/h 이상',
    '정속(가감속 ±0.3 m/s² 이내), 직선(조향 5° 이내), 평지(경사 2% 이내)일 때만 샘플을 모읍니다',
    `샘플 ${need}개(고속 정속 약 5분)부터 값이 생기고, 1분마다 저장되며 모든 주행이 누적됩니다`,
    '타이어·공기압이 바뀌면 약 6시간 주행 뒤 새 값으로 넘어갑니다',
    '계기판의 고정 오프셋(약 +2.5 km/h)은 주행 중 실시간으로 반영합니다',
  ],
};

type Copy = typeof ko;

const en: Copy = {
  title: 'GPS true speed calibration', guide: 'How it learns',
  learned: n => `State: learned · ${n} samples`,
  learning: (n, need) => `State: learning · ${n} / ${need} samples`,
  error: (percent, ratio) => `Wheel speed error: ${percent}% (true = wheel × ${ratio})`,
  spread: (p10, p90) => `Learned spread p10–p90: ${p10} – ${p90}`,
  applied: on => `Used for display and cameras: ${on ? 'on' : 'off'} (Joongyu Lab › Cruise & Speed › GPS true speed calibration)`,
  rules: need => [
    'Good GPS reception (accuracy within 5 m), at 36 km/h or more',
    'Collects samples only at a steady speed (within ±0.3 m/s²), on a straight (steering within 5°) and level road (slope within 2%)',
    `A value appears from ${need} samples (about 5 minutes at a steady high speed). It is saved every minute and adds up over all drives`,
    'After a tire or pressure change, the new value takes over in about 6 hours of driving',
    'The fixed offset of the instrument cluster (about +2.5 km/h) is taken into account live while driving',
  ],
};

const zh: Copy = {
  title: 'GPS 实际车速校正', guide: '学习说明',
  learned: n => `状态：已学习 · ${n} 个样本`,
  learning: (n, need) => `状态：学习中 · ${n} / ${need} 个样本`,
  error: (percent, ratio) => `轮速误差：${percent}%（实际 = 轮速 × ${ratio}）`,
  spread: (p10, p90) => `学习分布 p10～p90：${p10} ～ ${p90}`,
  applied: on => `用于显示和测速摄像头：${on ? '已开启' : '已关闭'}（Joongyu Lab › 巡航·速度 › GPS 实际车速校正）`,
  rules: need => [
    'GPS 信号良好（精度 5 m 以内），车速 36 km/h 以上',
    '仅在匀速（加减速 ±0.3 m/s² 以内）、直线（转向 5° 以内）、平路（坡度 2% 以内）时采集样本',
    `达到 ${need} 个样本（高速匀速约 5 分钟）后得出数值，每分钟保存一次，所有行程累计`,
    '更换轮胎或胎压变化后，行驶约 6 小时会过渡到新数值',
    '仪表的固定偏差（约 +2.5 km/h）在行驶中实时计入',
  ],
};

const copies: Record<Locale, Copy> = { ko, en, 'zh-Hans': zh };

export function describeGpsSpeed(data: GpsSpeed, locale: Locale) {
  const t = copies[locale];
  const samples = data.samples.toLocaleString(locale);
  const need = data.min_samples.toLocaleString(locale);
  const percent = (1 / data.ratio - 1) * 100;
  const state = data.ratio > 0 ? [
    t.learned(samples),
    t.error((percent >= 0 ? '+' : '') + percent.toFixed(1), data.ratio.toFixed(4)),
    ...(data.p10 && data.p90 ? [t.spread(data.p10.toFixed(4), data.p90.toFixed(4))] : []),
  ] : [t.learning(samples, need)];
  return { title: t.title, lines: [...state, t.applied(data.enabled)], guide: t.guide, rules: t.rules(need) };
}
