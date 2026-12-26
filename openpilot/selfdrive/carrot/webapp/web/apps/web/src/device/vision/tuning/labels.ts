import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  apply: '적용', step: (name: string, way: 'decrease' | 'increase') => name + (way === 'decrease' ? ' 감소' : ' 증가'),
  threshold: '신뢰도 기준', smoothing: '감지 결과 보정 시간', interval: '인식 간격',
  mismatch: '기기에서 받은 값이 다릅니다. 설정을 다시 열어 확인해 주세요.',
  unavailable: '진단 서버에 연결할 수 없습니다. 서버 상태를 확인해 주세요.',
  rejected: '기기가 설정을 거부했습니다. 입력값을 확인해 주세요.',
};

export const labels = {
  ko,
  en: {
    apply: 'Apply', step: (name: string, way: 'decrease' | 'increase') => (way === 'decrease' ? 'Decrease ' : 'Increase ') + name,
    threshold: 'Confidence threshold', smoothing: 'Smoothing time', interval: 'Inference interval',
    mismatch: 'The device returned different values. Reopen settings to check them.',
    unavailable: 'Can’t reach the diagnostics server. Check that it’s running.',
    rejected: 'The device rejected the settings. Check the values.',
  },
  'zh-Hans': {
    apply: '应用', step: (name: string, way: 'decrease' | 'increase') => (way === 'decrease' ? '减小 ' : '增大 ') + name,
    threshold: '置信度阈值', smoothing: '平滑时间', interval: '推理间隔',
    mismatch: '设备返回的值与保存的值不一致。请重新打开设置进行确认。',
    unavailable: '无法连接诊断服务器。请检查服务器是否正在运行。',
    rejected: '设备拒绝了这些设置。请检查输入的值。',
  },
} satisfies Record<Locale, typeof ko>;
