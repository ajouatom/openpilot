import type { GitAction } from '@carrot/protocol';
import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  close: koShell.close, clear: koShell.clear, empty: koShell.paletteNoResults,
  loading: '버전 정보를 불러오는 중입니다.', error: '버전 정보를 불러올 수 없습니다.', retry: '다시 시도',
  unsupported: '이 서버에서는 업데이트 조회를 지원하지 않습니다.',
  check: '업데이트 확인', recheck: '다시 확인', checking: '업데이트 확인 중…',
  current: '기기와 원격의 커밋이 일치합니다.', available: '새 업데이트가 있습니다.',
  ahead: '현재 브랜치가 원격 브랜치보다 앞서 있습니다.', diverged: '두 브랜치가 갈라져 자동으로 업데이트할 수 없습니다.',
  detached: '현재 커밋이 브랜치에 연결되어 있지 않습니다.', no_upstream: '비교할 원격 브랜치가 설정되어 있지 않습니다.',
  offline: '원격 저장소에 연결할 수 없습니다.', incomplete: '기기에 저장된 정보만으로는 버전을 비교할 수 없습니다.',
  cached: '기기에 저장된 정보 기준', checked: '최근 확인', shallow: '기기에 일부 커밋 내역만 저장되어 있습니다.',
  installed: '기기 HEAD', remote: '원격 후보', upstream: '연결된 브랜치',
  running: '실행 중', build: '웹 빌드', mismatch: '실행 중인 버전과 기기에 저장된 버전이 다릅니다.',
  pending: (n: number) => `미적용 커밋 ${n}개`, changes: (n: number) => `변경 내역 (${n})`,
  preview: (n: number) => `최근 ${n}개만 표시합니다.`, expand: '펼치기', collapse: '접기',
  branches: '브랜치 목록', history: '커밋 내역', noBranches: '조회할 브랜치가 없습니다.',
  search: '해시 또는 내용 검색', date: '커밋 날짜', allDates: '모든 날짜', undated: '날짜 없음', more: '더 보기',
  loadingHistory: '커밋 내역을 불러오는 중입니다.', historyError: '커밋 내역을 불러오지 못했습니다.',
  shown: (n: number) => `커밋 ${n}개 표시`, local: '기기 브랜치', remotes: '원격 브랜치',
  install: '설치', switch: '전환', resume: '돌아가기', restore: '복원', cancel: '취소',
  installRecordFailed: '설치 시각을 저장하지 못했습니다.',
  jobReceiptFailed: '작업 결과를 저장하지 못했습니다.',
  confirm: {
    install: '현재 브랜치를 아래 버전으로 업데이트할까요?',
    switch: '아래 원격 브랜치로 전환할까요?',
    local: '기기 브랜치로 전환할까요?',
    resume: '기기에 저장된 아래 브랜치로 돌아갈까요?',
    restore: '현재 브랜치를 그대로 두고 이 커밋을 사용할까요? 고급 Git의 브랜치 목록에서 돌아갈 수 있습니다.',
  },
  result: {
    applying: '기기 파일에 반영하는 중입니다.', applied: '기기 파일에 반영했습니다.', unchanged: '이미 적용된 버전입니다.',
    busy: '다른 작업이 진행 중입니다. 잠시 후 다시 확인하세요.',
    dirty: '기기에 수정한 파일이 있습니다. 변경 사항을 정리한 뒤 다시 시도하세요.',
    conflict: '브랜치나 커밋 정보가 바뀌었습니다. 다시 확인한 뒤 선택하세요.',
    diverged: '브랜치가 서로 달라 자동으로 합칠 수 없습니다.', offline: '원격 저장소에 연결할 수 없습니다. 연결을 확인하세요.',
    incomplete: '선택한 버전을 확인할 수 없습니다. 브랜치와 커밋을 다시 확인하세요.',
    failed: '변경에 실패했습니다. 현재 버전을 확인한 뒤 다시 시도하세요.',
    unknown: '작업 결과를 확인하지 못했습니다. 다시 시도하기 전에 현재 버전을 확인하세요.',
  },
};

const en: typeof ko = {
  close: enShell.close, clear: enShell.clear, empty: enShell.paletteNoResults,
  loading: 'Loading versions…', error: 'Could not load version information.', retry: 'Retry',
  unsupported: 'This server does not support update status.',
  check: 'Check for updates', recheck: 'Check again', checking: 'Checking for updates…',
  current: 'Local and remote commits match.', available: 'Update available',
  ahead: 'The local branch is ahead of the remote.', diverged: 'The branches have diverged. Automatic updates are unavailable.',
  detached: 'The current commit is not on a branch.', no_upstream: 'No upstream branch is configured.',
  offline: 'Could not reach the remote repository.', incomplete: 'There is not enough local history to compare versions.',
  cached: 'Based on data saved on this device', checked: 'Last checked', shallow: 'Only part of the commit history is stored on this device.',
  installed: 'Checkout', remote: 'Remote', upstream: 'Upstream',
  running: 'Running', build: 'Web build', mismatch: 'The running version or branch differs from the checkout.',
  pending: n => `${n} pending commit${n === 1 ? '' : 's'}`, changes: n => `Changes (${n})`,
  preview: n => `Showing the latest ${n}.`, expand: 'Expand', collapse: 'Collapse',
  branches: 'Branches', history: 'Commit history', noBranches: 'No branches found.',
  search: 'Hash or message', date: 'Commit date', allDates: 'All dates', undated: 'No date', more: 'Show more',
  loadingHistory: 'Loading commit history…', historyError: 'Could not load commit history.',
  shown: n => `Showing ${n} commit${n === 1 ? '' : 's'}`, local: 'Local branches', remotes: 'Remote branches',
  install: 'Install', switch: 'Switch', resume: 'Resume', restore: 'Restore', cancel: 'Cancel',
  installRecordFailed: 'Could not save the installation time.',
  jobReceiptFailed: 'Could not save the job result.',
  confirm: {
    install: 'Update the current branch to this version?',
    switch: 'Switch to this remote branch?',
    local: 'Switch to this local branch?',
    resume: 'Return to this branch on the device?',
    restore: 'Use this commit and leave your branch intact? You can return to the branch in Advanced Git.',
  },
  result: {
    applying: 'Updating device files…', applied: 'Updated the files on this device.', unchanged: 'This version is already installed.',
    busy: 'Another operation is in progress. Check again shortly.',
    dirty: 'The device has local changes. Resolve them before trying again.',
    conflict: 'The branch or commit changed. Check again and select a version.',
    diverged: 'The branches have diverged and cannot be merged automatically.',
    offline: 'Could not reach the remote repository. Check your connection.',
    incomplete: 'Could not verify this version. Check the branch and commit again.',
    failed: 'The change failed. Check the installed version and try again.',
    unknown: 'Could not confirm the result. Check the installed version before trying again.',
  },
};

const zh: typeof ko = {
  close: zhShell.close, clear: zhShell.clear, empty: zhShell.paletteNoResults,
  loading: '正在加载版本信息…', error: '无法加载版本信息。', retry: '重试',
  unsupported: '此服务器不支持查询更新状态。',
  check: '检查更新', recheck: '重新检查', checking: '正在检查更新…',
  current: '本地提交与远程提交一致。', available: '有可用更新',
  ahead: '当前分支领先于远程分支。', diverged: '本地和远程分支已分叉，无法自动更新。',
  detached: '当前提交未关联分支。', no_upstream: '尚未设置上游分支。',
  offline: '无法连接到远程仓库。', incomplete: '本地历史记录不足，无法比较版本。',
  cached: '基于设备上保存的信息', checked: '上次检查', shallow: '设备上仅保存了部分提交记录。',
  installed: '本地 HEAD', remote: '远程候选', upstream: '上游分支',
  running: '运行中', build: '网页构建', mismatch: '运行中的版本或分支与本地检出的不同。',
  pending: n => `${n} 个待应用的提交`, changes: n => `更改记录（${n}）`,
  preview: n => `仅显示最近 ${n} 条记录。`, expand: '展开', collapse: '收起',
  branches: '分支列表', history: '提交历史', noBranches: '没有可查看的分支。',
  search: '搜索提交哈希或内容', date: '提交日期', allDates: '所有日期', undated: '无日期', more: '显示更多',
  loadingHistory: '正在加载提交历史…', historyError: '无法加载提交历史。',
  shown: n => `已显示 ${n} 条提交`, local: '本地分支', remotes: '远程分支',
  install: '安装', switch: '切换', resume: '返回分支', restore: '还原', cancel: '取消',
  installRecordFailed: '无法保存安装时间。',
  jobReceiptFailed: '无法保存任务结果。',
  confirm: {
    install: '要将当前分支更新到此版本吗？',
    switch: '要切换到此远程分支吗？',
    local: '要切换到此本地分支吗？',
    resume: '要返回设备上的此分支吗？',
    restore: '要保留当前分支并使用此提交吗？可在高级 Git 的分支列表中返回原分支。',
  },
  result: {
    applying: '正在更新设备文件…', applied: '已更新设备文件。', unchanged: '已安装此版本。',
    busy: '其他操作正在进行中，请稍后重新检查。', dirty: '设备上有本地更改，请处理后重试。',
    conflict: '分支或提交已变更，请重新检查并选择版本。', diverged: '分支已分叉，无法自动合并。',
    offline: '无法连接到远程仓库，请检查网络。', incomplete: '无法验证此版本，请重新检查分支和提交。',
    failed: '更改失败，请检查当前版本后重试。', unknown: '无法确认操作结果，请先检查当前版本再重试。',
  },
};

export const labels = { ko, en, 'zh-Hans': zh };

// The same local-branch request switches branches or returns from a detached commit.
export function actionCopy(t: typeof ko, action: GitAction, branch?: string | null) {
  return action === 'resume' && branch
    ? { label: t.switch, prompt: t.confirm.local }
    : { label: t[action], prompt: t.confirm[action] };
}
