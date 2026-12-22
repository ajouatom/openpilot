import { preferenceLabels } from './labels.ts';

const ko = {
  ...preferenceLabels.ko,
  edit: '주소 변경', address: '새 전송 주소', managed: '호스트에서 관리하는 주소입니다.',
  help: '경로를 포함한 전체 주소를 입력하세요. 비워 두면 기본 주소를 사용합니다.',
  invalidAddress: '사용자 정보, 쿼리, #이 없는 HTTP 또는 HTTPS 주소를 입력하세요.',
  test: '연결 확인', testDefault: '기본 주소 확인', checking: '연결 확인 중…',
  connected: '서버에 연결했습니다.', unreachable: '서버에 연결하지 못했습니다.',
};
const en: typeof ko = {
  ...preferenceLabels.en,
  edit: 'Change address', address: 'New upload address', managed: 'The host manages this address.',
  help: 'Enter the full address including the path. Leave it blank to use the default.',
  invalidAddress: 'Enter an HTTP or HTTPS address without credentials, a query or a fragment.',
  test: 'Test connection', testDefault: 'Test default', checking: 'Testing connection…',
  connected: 'Connected to the server.', unreachable: 'Could not connect to the server.',
};
const zh: typeof ko = {
  ...preferenceLabels['zh-Hans'],
  edit: '更改地址', address: '新上传地址', managed: '此地址由主机管理。',
  help: '请输入包含路径的完整地址。留空则使用默认地址。',
  invalidAddress: '请输入不含用户信息、查询参数或片段标识符的 HTTP 或 HTTPS 地址。',
  test: '测试连接', testDefault: '测试默认地址', checking: '正在测试连接…',
  connected: '已连接到服务器。', unreachable: '无法连接到服务器。',
};
export const uploadLabels = { ko, en, 'zh-Hans': zh };
