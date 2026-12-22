import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../labels';
import { downloadLabels } from '../download/labels';

const ko = {
  active: '녹화 중 또는 저장 미완료', empty: '저장된 화면 녹화가 없습니다.', more: '녹화 더 보기',
  listError: '녹화 목록을 불러오지 못했습니다.', menu: '더보기', info: '파일 정보',
  infoError: '파일 정보를 불러오지 못했습니다.', recorded: '녹화 시각', modified: '수정 시각',
  duration: '길이', size: '크기', format: '형식', resolution: '해상도', fps: '프레임 속도 (FPS)', codec: '코덱',
  play: '녹화 재생', previous: '이전 녹화', next: '다음 녹화',
  remove: '삭제', confirm: '녹화 삭제', cancel: '취소', deleting: '삭제 중', deleted: '녹화를 삭제했습니다.',
  warning: (name: string) => `기기에서 ‘${name}’ 파일을 삭제합니다. 되돌릴 수 없습니다.`,
  deleteError: '삭제 여부를 확인하지 못했습니다. 목록을 새로고침하세요.',
};

const en: typeof ko = {
  active: 'Recording in progress or unfinished', empty: 'No screen recordings saved.', more: 'Load more recordings',
  listError: 'Could not load recordings.', menu: 'More actions', info: 'File info',
  infoError: 'Could not load file info.', recorded: 'Recorded', modified: 'Modified',
  duration: 'Length', size: 'Size', format: 'Format', resolution: 'Resolution', fps: 'Frame rate (FPS)', codec: 'Codec',
  play: 'Play recording', previous: 'Previous recording', next: 'Next recording',
  remove: 'Delete', confirm: 'Delete recording', cancel: 'Cancel', deleting: 'Deleting', deleted: 'Recording deleted.',
  warning: name => `Delete “${name}” from the device? This cannot be undone.`,
  deleteError: 'Could not confirm deletion. Refresh the list to check.',
};

const zh: typeof ko = {
  active: '正在录制或保存未完成', empty: '没有已保存的屏幕录像。', more: '加载更多录像',
  listError: '无法加载录像列表。', menu: '更多操作', info: '文件信息',
  infoError: '无法加载文件信息。', recorded: '录制时间', modified: '修改时间',
  duration: '时长', size: '大小', format: '格式', resolution: '分辨率', fps: '帧率 (FPS)', codec: '编解码器',
  play: '播放录像', previous: '上一个录像', next: '下一个录像',
  remove: '删除', confirm: '删除录像', cancel: '取消', deleting: '正在删除', deleted: '已删除录像。',
  warning: name => `将从设备中删除“${name}”。此操作无法撤销。`,
  deleteError: '无法确认是否已删除。请刷新列表查看。',
};

const copy = { ko, en, 'zh-Hans': zh };
export function recordingLabels(locale: Locale) {
  return { ...labels[locale], ...copy[locale], download: downloadLabels[locale].save };
}

export type RecordingLabels = ReturnType<typeof recordingLabels>;
