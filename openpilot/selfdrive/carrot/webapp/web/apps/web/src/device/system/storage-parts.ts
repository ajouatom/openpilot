import type { Locale } from '@/shared/lib/shell-copy';

/** Bytes on the data partition, as the installed server counts them. */
export type StorageReading = { free: number; total: number; sizes: Record<string, number> };
export type StorageUnit = 'GiB' | 'GB';

const ko = {
  free: '남음', total: '전체', switch: '용량 단위 변경', title: '저장 공간',
  software: '소프트웨어', carrot: 'Carrot 데이터', logs: '주행 로그', video: '주행 영상', screen: '화면 녹화', other: '기타',
};
const en: typeof ko = {
  free: 'free', total: 'Total', switch: 'Switch to', title: 'Storage',
  software: 'Software', carrot: 'Carrot data', logs: 'Drive logs', video: 'Drive video', screen: 'Screen recordings', other: 'Other',
};
const zh: typeof ko = {
  free: '剩余空间', total: '总计', switch: '切换单位', title: '存储空间',
  software: '软件', carrot: 'Carrot 数据', logs: '行车日志', video: '行车视频', screen: '屏幕录像', other: '其他',
};
export const storageLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };

const measured = ['software', 'carrot', 'logs', 'video', 'screen'] as const;
const valid = (bytes: number) => Number.isFinite(bytes) && bytes >= 0;

/** Whatever is used but not counted belongs to `other`. An unusable reading gives nothing. */
export function storageParts({ free, total, sizes }: StorageReading) {
  if (!valid(free) || !valid(total) || !total || free > total || !measured.every(kind => valid(sizes?.[kind]))) return;
  let remaining = total - free;
  const parts = measured.map(kind => {
    const bytes = Math.min(remaining, sizes[kind]);
    remaining -= bytes;
    return { kind, bytes };
  });
  return [...parts, { kind: 'other' as const, bytes: remaining }];
}

export function storageSize(bytes: number, unit: StorageUnit) {
  const amount = (bytes / (unit === 'GiB' ? 2 ** 30 : 1e9)).toFixed(1);
  return (bytes > 0 && amount === '0.0' ? '<0.1' : amount) + ' ' + unit;
}
