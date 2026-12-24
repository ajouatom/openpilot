// Shared by the device and the preview so each entry describes its own reset scope.
export const cameraReset = {
  title: { ko: '카메라 보정 초기화', en: 'Reset camera calibration', 'zh-Hans': '重置摄像头校准' },
  description: {
    ko: '카메라 보정값만 지우고 재부팅을 요청합니다. 주행 학습값은 유지됩니다.',
    en: 'Clear only camera calibration and request a restart. Driving adaptations are kept.',
    'zh-Hans': '仅清除摄像头校准数据并请求重启。保留驾驶学习数据。',
  },
};

export const deviceReset = {
  title: { ko: '보정·학습값 초기화', en: 'Reset calibration and learned values', 'zh-Hans': '重置校准和驾驶学习数据' },
  description: {
    ko: '카메라 보정값과 조향·차량·지연 학습값을 지우고 주행 주기 갱신과 재부팅을 요청합니다.',
    en: 'Clear camera calibration and learned steering, vehicle and delay values. Request a new drive cycle and restart.',
    'zh-Hans': '清除摄像头校准及转向、车辆和延迟学习数据，请求刷新行驶周期并重启。',
  },
};
