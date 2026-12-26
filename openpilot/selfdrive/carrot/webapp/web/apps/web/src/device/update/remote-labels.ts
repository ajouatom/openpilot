import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '원격 저장소', add: '원격 저장소 추가', other: '직접 입력',
  empty: '등록된 원격 저장소가 없습니다.', hidden: '주소 숨김', readOnly: '이 서버에서는 주소를 확인만 할 수 있습니다.',
  name: '원격 이름', url: '저장소 주소',
  help: '비밀번호나 토큰이 없는 HTTPS 또는 SSH 주소를 입력하세요.',
  invalidName: '공백이나 슬래시가 없는 Git 원격 이름을 입력하세요.',
  invalidUrl: 'HTTPS 또는 SSH 저장소 주소를 확인하세요. 로그인 정보나 쿼리 문자열은 사용할 수 없습니다.',
  invalid: '원격 이름과 저장소 주소를 확인한 뒤 다시 시도하세요.',
  prompt: '선택한 저장소를 이후 작업의 기준으로 사용합니다.',
  loading: '원격 저장소를 불러오는 중입니다.', saved: '원격 저장소 주소를 저장했습니다.',
  conflict: '저장소 설정이 바뀌었거나 다른 작업이 진행 중입니다. 목록을 확인한 뒤 다시 시도하세요.',
  unknown: '저장 여부를 확인하지 못했습니다. 다시 시도하기 전에 현재 주소를 확인하세요.',
  loadError: '원격 저장소 목록을 불러오지 못했습니다.',
};

const en: typeof ko = {
  title: 'Remote repository', add: 'Add remote', other: 'Enter an address',
  empty: 'No Git remotes configured.', hidden: 'URL hidden', readOnly: 'Git remotes are read-only on this server.',
  name: 'Remote name', url: 'Repository URL',
  help: 'Enter an HTTPS or SSH URL without a password or token.',
  invalidName: 'Enter a Git remote name without spaces or slashes.',
  invalidUrl: 'Check the HTTPS or SSH URL. Remove any credentials or query parameters.',
  invalid: 'Check the remote name and URL, then try again.',
  prompt: 'Use the selected repository for future operations.',
  loading: 'Loading Git remotes…', saved: 'Remote URL saved.',
  conflict: 'The remote settings changed or Git is busy. Review the list before trying again.',
  unknown: 'Could not confirm the save. Check the current URL before trying again.',
  loadError: 'Could not load Git remotes.',
};

const zh: typeof ko = {
  title: '远程仓库', add: '添加远程仓库', other: '输入地址',
  empty: '尚未配置远程仓库。', hidden: '地址已隐藏', readOnly: '此服务器仅允许查看远程仓库。',
  name: '远程仓库名称', url: '仓库地址',
  help: '请输入不含密码或令牌的 HTTPS 或 SSH 地址。',
  invalidName: '请输入不含空格或斜杠的 Git 远程仓库名称。',
  invalidUrl: '请检查 HTTPS 或 SSH 地址，移除登录凭据和查询参数。',
  invalid: '请检查远程仓库名称和地址后重试。',
  prompt: '后续操作将使用所选仓库。',
  loading: '正在加载远程仓库…', saved: '远程仓库地址已保存。',
  conflict: '仓库配置有变或 Git 正忙。请核对列表后重试。',
  unknown: '无法确认是否已保存。请先检查当前地址再重试。',
  loadError: '无法加载远程仓库列表。',
};

export const remoteLabels = { ko, en, 'zh-Hans': zh } satisfies Record<Locale, typeof ko>;
