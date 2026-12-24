import { stockEn, stockKo, stockZh } from '../../shared/lib/stock-copy/index.ts';
import { copy } from '../settings/labels.ts';

const ko = {
  ...copy.ko, ...stockKo, apply: '적용', unavailable: '정보 없음',
  error: '기기 설정을 불러올 수 없습니다.', retry: '다시 시도', unsupported: '이 기기에서는 조회할 수 없습니다.',
  forbidden: '현재 기기 상태에서는 이 설정을 변경할 수 없습니다.', confirm: '기기에서 ‘{action}’ 설정을 켤까요?',
  done: '기기에서 ‘{action}’ 작업을 마쳤습니다.',
  DongleId: '동글 ID', HardwareSerial: '시리얼', DevicePosition: '장착 위치',
  GitBranch: '브랜치', GitCommit: '커밋',
  LastUpdateTime: '최근 업데이트',
  ip: '로컬 IP', noNetworks: '표시할 Wi-Fi 네트워크가 없습니다.', sim: 'SIM 상태', secure: '보안',
  hotspot: '테더링', roaming: '로밍', metered: '데이터 사용량 제한', apn: 'APN', apnAuto: '자동 설정',
  rescan: '새로 고침', rescanning: '주변 네트워크를 찾는 중입니다.', rescanFailed: '네트워크를 새로 고치지 못했습니다.',
  update: '업데이트 확인과 설치', sshKeys: 'SSH 키 관리', noDocument: '이 기기의 인증 문서가 웹에 없습니다.',
  pitch: '피치', yaw: '요', uncalibrated: '보정 전', calibrated: '보정 완료', invalidCalibration: '보정 오류',
  recalibrating: '재보정 중',
};
export type Labels = typeof ko;
const en: Labels = {
  ...copy.en, ...stockEn, apply: 'Apply', unavailable: 'No data',
  error: 'Could not load device settings.', retry: 'Retry', unsupported: 'Unavailable on this device.',
  forbidden: 'This setting cannot be changed in the current device state.', confirm: 'Turn on “{action}” on the device?',
  done: '“{action}” completed on the device.',
  DongleId: 'Dongle ID', HardwareSerial: 'Serial', DevicePosition: 'Mount position',
  GitBranch: 'Branch', GitCommit: 'Commit',
  LastUpdateTime: 'Last updated',
  ip: 'Local IP', noNetworks: 'No Wi-Fi networks to display.', sim: 'SIM state', secure: 'Secured',
  hotspot: 'Tethering', roaming: 'Roaming', metered: 'Metered connection', apn: 'APN', apnAuto: 'Automatic',
  rescan: 'Refresh', rescanning: 'Looking for nearby networks…', rescanFailed: 'Could not refresh the networks.',
  update: 'Check for and install updates', sshKeys: 'Manage SSH keys', noDocument: 'No certification document is available for this device.',
  pitch: 'Pitch', yaw: 'Yaw', uncalibrated: 'Uncalibrated', calibrated: 'Calibrated', invalidCalibration: 'Invalid calibration',
  recalibrating: 'Recalibrating',
};
const zh: Labels = {
  ...copy['zh-Hans'], ...stockZh, apply: '应用', unavailable: '暂无数据',
  error: '无法加载设备设置。', retry: '重试', unsupported: '此设备不支持查看此项。',
  forbidden: '当前设备状态下无法更改此设置。', confirm: '要在设备上开启“{action}”吗？',
  done: '已在设备上完成“{action}”。',
  DongleId: 'Dongle ID', HardwareSerial: '序列号', DevicePosition: '安装位置',
  GitBranch: '分支', GitCommit: '提交',
  LastUpdateTime: '最近更新',
  ip: '本地 IP', noNetworks: '没有可显示的 Wi-Fi 网络。', sim: 'SIM 状态', secure: '加密',
  hotspot: '网络共享', roaming: '漫游', metered: '按流量计费', apn: 'APN', apnAuto: '自动设置',
  rescan: '刷新', rescanning: '正在查找附近的网络。', rescanFailed: '无法刷新网络。',
  update: '检查并安装更新', sshKeys: '管理 SSH 密钥', noDocument: '此设备没有可显示的认证文件。',
  pitch: '俯仰角', yaw: '偏航角', uncalibrated: '未校准', calibrated: '已校准', invalidCalibration: '校准无效',
  recalibrating: '正在重新校准',
};
export const labels = { ko, en, 'zh-Hans': zh };
