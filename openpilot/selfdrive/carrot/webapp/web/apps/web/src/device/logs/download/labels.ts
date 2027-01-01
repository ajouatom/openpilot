import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '선택 다운로드', byTime: '시간으로 받기', save: '다운로드', file: (name: string) => `${name} 다운로드`, cancel: '취소', types: '파일 종류', single: '개별 파일',
  front: '전방 영상', wide: '광각 영상', rlog: '전체 로그', driver: '운전자 영상', video: '저용량 영상', qlog: '요약 로그',
  files: (n: number) => `파일 ${n}개`,
  missing: (n: number) => `${n}개 구간에 파일이 없습니다.`,
  choose: '파일 종류를 선택하세요.', none: '선택한 종류의 파일이 없습니다.',
  error: '다운로드할 파일을 확인하지 못했습니다.',
  timezone: (offset: string) => `이 브라우저의 시간대 기준입니다 (UTC${offset})`, whole: '선택 시간과 겹치는 원본 세그먼트 전체가 포함됩니다. 앞뒤 영상과 위치 정보가 들어갈 수 있습니다.',
  start: '시작', end: '종료', dateOf: (name: string) => `${name} 날짜`, timeOf: (name: string) => `${name} 시각`,
  check: '포함 파일 확인', tar: 'TAR 다운로드', checking: '저장된 파일을 확인하는 중…',
  invalidTime: '종료 시각은 시작 시각보다 늦어야 합니다.', rangeError: '저장 파일을 확인하지 못했습니다. 다시 시도하세요.',
  included: '실제 포함 구간', gaps: '요청 범위에서 빠진 구간', absent: '누락된 파일',
  untimed: (n: number) => `저장된 세그먼트 중 ${n}개의 기록 시각을 확인할 수 없습니다.`,
};

type Labels = typeof ko;

const en: Labels = {
  title: 'Download selected', byTime: 'Download by time', save: 'Download', file: name => `Download ${name}`, cancel: 'Cancel', types: 'File types', single: 'Individual files',
  front: 'Front camera', wide: 'Wide camera', rlog: 'Full log', driver: 'Driver camera', video: 'Low-resolution video', qlog: 'Reduced log',
  files: n => n === 1 ? '1 file' : `${n} files`,
  missing: n => n === 1 ? 'Missing in 1 segment.' : `Missing in ${n} segments.`,
  choose: 'Choose a file type.', none: 'No files available for the selected types.',
  error: 'Could not check which files are available.',
  timezone: offset => `Times are in this browser's time zone (UTC${offset})`, whole: 'Includes entire original segments overlapping this interval. They may contain extra footage and location data.',
  start: 'Start', end: 'End', dateOf: name => `${name} date`, timeOf: name => `${name} time`,
  check: 'Check files', tar: 'Download TAR', checking: 'Checking recordings…',
  invalidTime: 'The end must be after the start.', rangeError: 'Could not check recordings. Try again.',
  included: 'Included recording ranges', gaps: 'Uncovered requested times', absent: 'Unavailable files',
  untimed: n => n === 1 ? '1 stored segment has no usable timestamp.' : `${n} stored segments have no usable timestamp.`,
};

const zh: Labels = {
  title: '下载所选', byTime: '按时间下载', save: '下载', file: name => `下载 ${name}`, cancel: '取消', types: '文件类型', single: '单个文件',
  front: '前方视频', wide: '广角视频', rlog: '完整日志', driver: '驾驶员视频', video: '低分辨率视频', qlog: '精简日志',
  files: n => `${n} 个文件`,
  missing: n => `${n} 个片段缺少文件。`,
  choose: '请选择文件类型。', none: '所选类型没有可用文件。',
  error: '无法确认可下载的文件。',
  timezone: offset => `时间按此浏览器的时区显示 (UTC${offset})`, whole: '下载与所选时段重叠的完整原始片段，可能包含该时段前后的视频及位置信息。',
  start: '开始', end: '结束', dateOf: name => `${name}日期`, timeOf: name => `${name}时间`,
  check: '检查文件', tar: '下载 TAR', checking: '正在检查记录…',
  invalidTime: '结束时间必须晚于开始时间。', rangeError: '无法检查记录，请重试。',
  included: '实际包含的时段', gaps: '请求内未覆盖的时段', absent: '缺失文件',
  untimed: n => `有 ${n} 个已存储片段缺少可用的时间戳。`,
};

export const downloadLabels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
