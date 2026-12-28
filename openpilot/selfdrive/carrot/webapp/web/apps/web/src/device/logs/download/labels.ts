import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '선택 다운로드', byTime: '시간으로 받기', save: '다운로드', file: (name: string) => `${name} 다운로드`, cancel: '취소', types: '파일 종류', single: '개별 파일',
  front: '전방 영상', wide: '광각 영상', rlog: '전체 로그', driver: '운전자 영상', video: '저용량 영상', qlog: '요약 로그',
  files: (n: number) => `파일 ${n}개`,
  missing: (n: number) => `${n}개 구간에 파일이 없습니다.`,
  choose: '파일 종류를 선택하세요.', none: '선택한 종류의 파일이 없습니다.',
  error: '다운로드할 파일을 확인하지 못했습니다.',
};

type Labels = typeof ko;

const en: Labels = {
  title: 'Download selected', byTime: 'Download by time', save: 'Download', file: name => `Download ${name}`, cancel: 'Cancel', types: 'File types', single: 'Individual files',
  front: 'Front camera', wide: 'Wide camera', rlog: 'Full log', driver: 'Driver camera', video: 'Low-resolution video', qlog: 'Reduced log',
  files: n => n === 1 ? '1 file' : `${n} files`,
  missing: n => n === 1 ? 'Missing in 1 segment.' : `Missing in ${n} segments.`,
  choose: 'Choose a file type.', none: 'No files available for the selected types.',
  error: 'Could not check which files are available.',
};

const zh: Labels = {
  title: '下载所选', byTime: '按时间下载', save: '下载', file: name => `下载 ${name}`, cancel: '取消', types: '文件类型', single: '单个文件',
  front: '前方视频', wide: '广角视频', rlog: '完整日志', driver: '驾驶员视频', video: '低分辨率视频', qlog: '精简日志',
  files: n => `${n} 个文件`,
  missing: n => `${n} 个片段缺少文件。`,
  choose: '请选择文件类型。', none: '所选类型没有可用文件。',
  error: '无法确认可下载的文件。',
};

export const downloadLabels: Record<Locale, Labels> = { ko, en, 'zh-Hans': zh };
