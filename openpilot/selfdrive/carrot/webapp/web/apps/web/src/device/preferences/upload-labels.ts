import { preferenceLabels } from './labels.ts';

const ko = {
  ...preferenceLabels.ko,
  address: '서버 주소', managed: '호스트에서 관리하는 주소입니다.',
  help: '로그 전송에 사용할 HTTP(S) 주소입니다. 비우면 기본 주소로 돌아갑니다.', pathHidden: '저장한 경로는 표시하지 않습니다.',
  invalidAddress: '인증 정보, 쿼리, #이 없는 HTTP(S) 주소를 입력하세요.',
  test: '연결 테스트', checking: '연결 확인 중…',
  connected: '연결 성공', unreachable: '연결 실패 · 서버 주소를 확인하세요.',
};
const en: typeof ko = {
  ...preferenceLabels.en,
  address: 'Server address', managed: 'The host manages this address.',
  help: 'Use an HTTP(S) address for log uploads. Clear to restore the default.', pathHidden: 'The saved path is not shown.',
  invalidAddress: 'Enter an HTTP(S) address without credentials, query or fragment.',
  test: 'Test connection', checking: 'Testing connection…',
  connected: 'Connection succeeded', unreachable: 'Connection failed. Check the server address.',
};
const zh: typeof ko = {
  ...preferenceLabels['zh-Hans'],
  address: '服务器地址', managed: '此地址由主机管理。',
  help: '请输入日志上传的 HTTP(S) 地址。留空可恢复默认值。', pathHidden: '不显示已保存的路径。',
  invalidAddress: '请输入不含凭据、查询参数或片段的 HTTP(S) 地址。',
  test: '测试连接', checking: '正在测试连接…',
  connected: '连接成功', unreachable: '连接失败，请检查服务器地址。',
};
export const uploadLabels = { ko, en, 'zh-Hans': zh };
