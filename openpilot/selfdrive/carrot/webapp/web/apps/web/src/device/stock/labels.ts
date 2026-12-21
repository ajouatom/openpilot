import { stockEn, stockKo, stockZh } from '../../shared/lib/stock-copy/index.ts';
import { copy } from '../settings/labels.ts';

const ko = {
  ...copy.ko, ...stockKo, unavailable: '확인 불가',
  error: '기기 설정을 불러올 수 없습니다.', retry: '다시 시도', unsupported: '이 기기에서는 조회할 수 없습니다.',
  forbidden: '현재 기기 상태에서는 이 설정을 변경할 수 없습니다.', confirm: '기기에서 ‘{action}’ 설정을 켤까요?',
  DeviceType: '기기 유형', DongleId: '동글 ID', HardwareSerial: '시리얼',
  GitBranch: '브랜치', GitCommit: '커밋', UpdaterCurrentDescription: '현재 빌드', UpdaterState: '업데이트 상태',
  UpdaterTargetBranch: '대상 브랜치', LastUpdateTime: '최근 업데이트',
  idle: '대기 중', checking: '확인 중', downloading: '다운로드 중', finalizing: '마무리 중',
  ip: '로컬 IP', noNetworks: '표시할 Wi-Fi 네트워크가 없습니다.',
  pitch: '피치', yaw: '요', uncalibrated: '보정 전', calibrated: '보정 완료', invalidCalibration: '보정 오류',
  recalibrating: '재보정 중',
};
export type Labels = typeof ko;
const en: Labels = {
  ...copy.en, ...stockEn,
  error: 'Could not load device settings.', retry: 'Retry', unsupported: 'Unavailable on this device.',
  forbidden: 'This setting cannot be changed in the current device state.', confirm: 'Turn on “{action}” on the device?',
  DeviceType: 'Device type', DongleId: 'Dongle ID', HardwareSerial: 'Serial',
  GitBranch: 'Branch', GitCommit: 'Commit', UpdaterCurrentDescription: 'Current build', UpdaterState: 'Update status',
  UpdaterTargetBranch: 'Target branch', LastUpdateTime: 'Last updated',
  idle: 'Idle', checking: 'Checking', downloading: 'Downloading', finalizing: 'Finalizing',
  ip: 'Local IP', noNetworks: 'No Wi-Fi networks to display.',
  pitch: 'Pitch', yaw: 'Yaw', uncalibrated: 'Uncalibrated', calibrated: 'Calibrated', invalidCalibration: 'Invalid calibration',
  recalibrating: 'Recalibrating',
};
const zh: Labels = {
  ...copy['zh-Hans'], ...stockZh,
  error: '无法加载设备设置。', retry: '重试', unsupported: '此设备不支持查看此项。',
  forbidden: '当前设备状态下无法更改此设置。', confirm: '要在设备上开启“{action}”吗？',
  DeviceType: '设备类型', DongleId: 'Dongle ID', HardwareSerial: '序列号',
  GitBranch: '分支', GitCommit: '提交', UpdaterCurrentDescription: '当前构建', UpdaterState: '更新状态',
  UpdaterTargetBranch: '目标分支', LastUpdateTime: '最近更新',
  idle: '空闲', checking: '正在检查', downloading: '正在下载', finalizing: '即将完成',
  ip: '本地 IP', noNetworks: '没有可显示的 Wi-Fi 网络。',
  pitch: '俯仰角', yaw: '偏航角', uncalibrated: '未校准', calibrated: '已校准', invalidCalibration: '校准无效',
  recalibrating: '正在重新校准',
};
export const labels = { ko, en, 'zh-Hans': zh };
