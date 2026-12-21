import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '인식 설정', bsd: '사각지대 감지', lane: '차선 인식',
  threshold: '신뢰도 기준', smoothing: '감지 결과 보정 시간', baseInterval: '기본 인식 간격', interval: '인식 간격',
  mismatch: '기기에서 받은 값이 다릅니다. 설정을 다시 열어 확인해 주세요.',
  unavailable: '진단 서버에 연결할 수 없습니다. 서버 상태를 확인해 주세요.',
  rejected: '기기가 설정을 거부했습니다. 입력값을 확인해 주세요.',
};

export const labels = {
  ko,
  en: {
    title: 'Detection settings', bsd: 'Blind spot detection', lane: 'Lane detection',
    threshold: 'Confidence threshold', smoothing: 'Smoothing time', baseInterval: 'Base inference interval', interval: 'Inference interval',
    mismatch: 'The device returned different values. Reopen settings to check them.',
    unavailable: 'Can’t reach the diagnostics server. Check that it’s running.',
    rejected: 'The device rejected the settings. Check the values.',
  },
  'zh-Hans': {
    title: '检测设置', bsd: '盲区检测', lane: '车道线检测',
    threshold: '置信度阈值', smoothing: '平滑时间', baseInterval: '基础推理间隔', interval: '推理间隔',
    mismatch: '设备返回的值与保存的值不一致。请重新打开设置进行确认。',
    unavailable: '无法连接诊断服务器。请检查服务器是否正在运行。',
    rejected: '设备拒绝了这些设置。请检查输入的值。',
  },
} satisfies Record<Locale, Record<keyof typeof ko, string>>;
