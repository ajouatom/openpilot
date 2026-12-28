import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../labels';
import { downloadLabels } from '../download/labels';

const ko = {
  active: '녹화 중 또는 저장 미완료', info: '파일 정보',
  infoError: '파일 정보를 불러오지 못했습니다.', recorded: '녹화 시각', modified: '수정 시각',
  duration: '길이', size: '크기', format: '형식', resolution: '해상도', fps: 'FPS', frames: '프레임', codec: '코덱',
  open: (name: string) => `녹화 재생 · ${name}`, previous: '이전 녹화', next: '다음 녹화',
  remove: '삭제', confirm: '기록 삭제', cancel: '취소', deleting: '삭제 중', deleted: '녹화 목록에서 삭제했습니다.',
  warning: (name: string) => `‘${name}’ 파일을 기기에서 삭제합니다. 되돌릴 수 없습니다.`,
  deleteError: '삭제 여부를 확인하지 못했습니다. 목록에서 확인하세요.',
};

const en: typeof ko = {
  active: 'Recording in progress or unfinished', info: 'File info',
  infoError: 'Could not load file info.', recorded: 'Recorded', modified: 'Modified',
  duration: 'Length', size: 'Size', format: 'Format', resolution: 'Resolution', fps: 'FPS', frames: 'Frames', codec: 'Codec',
  open: name => `Play recording · ${name}`, previous: 'Previous recording', next: 'Next recording',
  remove: 'Delete', confirm: 'Delete record', cancel: 'Cancel', deleting: 'Deleting', deleted: 'Recording removed from the list.',
  warning: name => `Delete “${name}” from the device? This cannot be undone.`,
  deleteError: 'Could not confirm deletion. Check the list.',
};

const zh: typeof ko = {
  active: '正在录制或保存未完成', info: '文件信息',
  infoError: '无法加载文件信息。', recorded: '录制时间', modified: '修改时间',
  duration: '时长', size: '大小', format: '格式', resolution: '分辨率', fps: 'FPS', frames: '帧数', codec: '编解码器',
  open: name => `播放录制视频 · ${name}`, previous: '上一个录像', next: '下一个录像',
  remove: '删除', confirm: '删除记录', cancel: '取消', deleting: '正在删除', deleted: '已从列表中删除录像。',
  warning: name => `将从设备中删除“${name}”。此操作无法撤销。`,
  deleteError: '无法确认是否已删除。请在列表中查看。',
};

const copy = { ko, en, 'zh-Hans': zh };
export function recordingLabels(locale: Locale) {
  const { save: download, file } = downloadLabels[locale];
  return { ...labels[locale], ...copy[locale], download, file };
}

export type RecordingLabels = ReturnType<typeof recordingLabels>;
