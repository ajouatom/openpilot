import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  close: koShell.close, clear: koShell.clear, empty: koShell.paletteNoResults,
  loading: '버전 정보를 불러오는 중입니다.', error: '버전 정보를 불러올 수 없습니다.', retry: '다시 시도',
  unsupported: '이 서버에서는 업데이트 조회를 지원하지 않습니다.',
  check: '업데이트 확인', recheck: '다시 확인', checking: '업데이트 확인 중…',
  current: '현재 버전과 원격 버전이 같습니다.', available: '새 업데이트가 있습니다.',
  ahead: '현재 브랜치가 원격 브랜치보다 앞서 있습니다.', diverged: '기기와 원격 브랜치에 각각 새 커밋이 있습니다.',
  detached: '현재 커밋이 브랜치에 연결되어 있지 않습니다.', no_upstream: '비교할 원격 브랜치가 설정되어 있지 않습니다.',
  offline: '원격 저장소에 연결할 수 없습니다.', incomplete: '기기에 저장된 정보만으로는 버전을 비교할 수 없습니다.',
  cached: '기기에 저장된 정보 기준', checked: '최근 확인', shallow: '기기에 일부 커밋 내역만 저장되어 있습니다.',
  installed: '현재 버전', remote: '원격 버전', upstream: '연결된 브랜치',
  pending: (n: number) => `미적용 커밋 ${n}개`, changes: (n: number) => `변경 내역 (${n})`,
  preview: (n: number) => `최근 ${n}개만 표시합니다.`, expand: '펼치기', collapse: '접기',
  branches: '브랜치 목록', history: '커밋 내역', noBranches: '조회할 브랜치가 없습니다.',
  search: '해시 또는 내용 검색', date: '커밋 날짜', allDates: '모든 날짜', undated: '날짜 없음', more: '더 보기',
};

const en: typeof ko = {
  close: enShell.close, clear: enShell.clear, empty: enShell.paletteNoResults,
  loading: 'Loading versions…', error: 'Could not load version information.', retry: 'Retry',
  unsupported: 'This server does not support update status.',
  check: 'Check for updates', recheck: 'Check again', checking: 'Checking for updates…',
  current: 'Installed and remote versions match.', available: 'Update available',
  ahead: 'The installed branch is ahead of the remote.', diverged: 'Both the device and the remote have new commits.',
  detached: 'The current commit is not on a branch.', no_upstream: 'No upstream branch is configured.',
  offline: 'Could not reach the remote repository.', incomplete: 'There is not enough local history to compare versions.',
  cached: 'Based on data saved on this device', checked: 'Last checked', shallow: 'Only part of the commit history is stored on this device.',
  installed: 'Installed', remote: 'Remote', upstream: 'Upstream',
  pending: n => `${n} pending commit${n === 1 ? '' : 's'}`, changes: n => `Changes (${n})`,
  preview: n => `Showing the latest ${n}.`, expand: 'Expand', collapse: 'Collapse',
  branches: 'Branches', history: 'Commit history', noBranches: 'No branches found.',
  search: 'Hash or message', date: 'Commit date', allDates: 'All dates', undated: 'No date', more: 'Show more',
};

const zh: typeof ko = {
  close: zhShell.close, clear: zhShell.clear, empty: zhShell.paletteNoResults,
  loading: '正在加载版本信息…', error: '无法加载版本信息。', retry: '重试',
  unsupported: '此服务器不支持查询更新状态。',
  check: '检查更新', recheck: '重新检查', checking: '正在检查更新…',
  current: '当前版本与远程版本一致。', available: '有可用更新',
  ahead: '当前分支领先于远程分支。', diverged: '设备和远程分支都有新提交。',
  detached: '当前提交未关联分支。', no_upstream: '尚未设置上游分支。',
  offline: '无法连接到远程仓库。', incomplete: '本地历史记录不足，无法比较版本。',
  cached: '基于设备上保存的信息', checked: '上次检查', shallow: '设备上仅保存了部分提交记录。',
  installed: '当前版本', remote: '远程版本', upstream: '上游分支',
  pending: n => `${n} 个待应用的提交`, changes: n => `更改记录（${n}）`,
  preview: n => `仅显示最近 ${n} 条记录。`, expand: '展开', collapse: '收起',
  branches: '分支列表', history: '提交历史', noBranches: '没有可查看的分支。',
  search: '搜索提交哈希或内容', date: '提交日期', allDates: '所有日期', undated: '无日期', more: '显示更多',
};

export const labels = { ko, en, 'zh-Hans': zh };
