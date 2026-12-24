import { copy } from './labels.ts';

const ko = {
  title: '수정이력', recent: '최근 {count}건', empty: '기록된 변경이 없습니다.', noResults: '검색 결과가 없습니다.',
  undo: '되돌리기', more: '이전 기록 더 보기', loading: copy.ko.loading, retry: '다시 시도',
  unavailable: '변경 기록을 불러오지 못했습니다.',
  verify: '기록 검증', verified: '기록 {count}건 검증 완료', broken: '기록 {count}번째에서 불일치가 발견됐습니다.',
  unreadable: '기록이 잘렸거나 읽을 수 없습니다.', unlinked: '앞 기록과 이어지지 않습니다.', altered: '저장된 뒤에 내용이 바뀌었습니다.',
  restarted: '{date}에 손상된 기록을 따로 보관하고 새 기록을 시작했습니다.',
  notRecorded: '방금 바뀐 값을 기록하지 못했습니다.',
  notice: '변경 기록이 손상되어 따로 보관하고 새 기록을 시작했습니다. 이전 기록은 설정 코드에서 볼 수 있습니다.',
  source: '변경 출처', allSources: '전체 출처', search: '설정 이름 또는 키 검색',
  web_ui: '웹', device: '기기에서 변경', profile: '프로필', voice_assistant: '음성 도우미', restore: '복원',
  reset_defaults: '기본값', intro: '초기 설정', undo_source: '되돌리기', popular: '인기값', unknown: '출처 모름',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  title: 'Change history', recent: 'Recent {count}', empty: 'No changes recorded yet.', noResults: 'No results found.',
  undo: 'Undo', more: 'Show older changes', loading: copy.en.loading, retry: 'Try again',
  unavailable: 'Could not load the change history.',
  verify: 'Verify history', verified: 'Verified {count} records', broken: 'Mismatch at record {count}.',
  unreadable: 'The record is cut off or unreadable.', unlinked: 'It does not follow the record before it.', altered: 'The record changed after it was saved.',
  restarted: 'A damaged history was set aside and a new one started on {date}.',
  notRecorded: 'The latest change could not be recorded.',
  notice: 'The change history was damaged. It was set aside and a new one was started. Earlier records are still listed under Settings code.',
  source: 'Change source', allSources: 'All sources', search: 'Search by setting or key',
  web_ui: 'Web', device: 'Changed on device', profile: 'Profile', voice_assistant: 'Voice assistant', restore: 'Restore',
  reset_defaults: 'Reset', intro: 'Initial setup', undo_source: 'Undo', popular: 'Popular', unknown: 'Unknown source',
};
const zh: Copy = {
  title: '修改历史', recent: '最近 {count} 条', empty: '暂无修改记录。', noResults: '没有搜索结果。',
  undo: '撤销', more: '查看更多历史记录', loading: copy['zh-Hans'].loading, retry: '重试',
  unavailable: '无法加载修改记录。',
  verify: '验证记录', verified: '已验证 {count} 条记录', broken: '第 {count} 条记录不一致。',
  unreadable: '记录不完整或无法读取。', unlinked: '与前一条记录不连续。', altered: '记录在保存后被更改。',
  restarted: '已于 {date} 另行保存损坏的记录，并开始新的记录。',
  notRecorded: '无法记录刚才的更改。',
  notice: '修改记录已损坏。原记录已另行保存，并开始了新的记录。之前的记录可在“设置识别码”中查看。',
  source: '更改来源', allSources: '全部来源', search: '搜索设置名或键名',
  web_ui: '网页', device: '设备端更改', profile: '配置文件', voice_assistant: '语音助手', restore: '恢复',
  reset_defaults: '恢复默认', intro: '初始设置', undo_source: '撤销', popular: '热门值', unknown: '来源未知',
};
export const historyLabels = { ko, en, 'zh-Hans': zh };

const sources = [
  'web_ui', 'device', 'profile', 'voice_assistant', 'restore', 'reset_defaults', 'intro', 'popular',
] as const;

/** One name per recorded source, shared by the setting and the whole history. */
export function sourceLabel(key: string, locale: keyof typeof historyLabels) {
  const t: Copy = historyLabels[locale];
  if (key === 'undo') return t.undo_source;
  return t[sources.find(source => source === key) ?? 'unknown'];
}
