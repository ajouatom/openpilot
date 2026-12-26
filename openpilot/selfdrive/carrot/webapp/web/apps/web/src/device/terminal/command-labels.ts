import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '명령', choose: '실행할 명령', run: '실행', retry: '다시 시도', help: '명령 사용법',
  'web-intro': '첫 설정 미리보기',
  loading: '명령 목록을 불러오는 중', running: '실행 중',
  unavailable: '사용할 수 있는 명령이 없습니다.', loadError: '명령 목록을 불러오지 못했습니다.',
  failed: '명령 결과를 확인할 수 없습니다.', empty: '출력이 없습니다.',
};

const en: typeof ko = {
  title: 'Commands', choose: 'Choose a command', run: 'Run', retry: 'Try again', help: 'Command help',
  'web-intro': 'Preview setup',
  loading: 'Loading commands', running: 'Running',
  unavailable: 'No commands available.', loadError: 'Could not load commands.',
  failed: 'Could not verify the command result.', empty: 'No output.',
};

const zh: typeof ko = {
  title: '命令', choose: '选择命令', run: '运行', retry: '重试', help: '命令用法',
  'web-intro': '预览初始设置',
  loading: '正在加载命令', running: '正在运行',
  unavailable: '没有可用命令。', loadError: '无法加载命令列表。', failed: '无法确认命令结果。', empty: '没有输出。',
};

export const commandLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
