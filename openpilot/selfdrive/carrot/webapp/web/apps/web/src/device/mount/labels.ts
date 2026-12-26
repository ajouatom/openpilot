import type { Locale } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  pitch: '위아래', roll: '수평', yaw: '좌우',
  Up: '위로', Down: '아래로', Left: '왼쪽으로', Right: '오른쪽으로', Cw: '시계 방향으로', Ccw: '시계 반대 방향으로',
  now: (way: string | undefined, angle: string) => `${way ? way + ' ' : ''}${angle}°`,
  turn: (way: string, amount: string) => `${way} ${amount}° 돌리기`, fits: '범위 안',
  good: '달아도 됩니다', bad: '각도를 맞춰 주세요', unknown: '확인 중',
  readings: '지금 각도',
  stage: '기기와 맞출 자리를 보여 주는 3D 그림. 끌면 보는 방향이 바뀝니다.',
  pad: '예시 기기 조종. 화살표 키로 기울이고 Shift와 좌우 화살표 키로 돌립니다.',
  flat: '이 브라우저에서는 3D 그림을 볼 수 없습니다. 숫자를 보고 맞춰 주세요.',
  notes: {
    wait: '각도를 읽고 있습니다.', off: '시동을 켜면 각도가 나옵니다.', nosensor: '센서를 읽지 못했습니다.',
    shaky: '흔들립니다. 가만히 대 주세요.', learning: '주행하며 다시 재고 있습니다.',
    parked: '평지에서 맞춰 주세요. 좌우는 주행하면 나옵니다.', moved: '좌우는 주행하면 나옵니다.', live: '',
    sample: '예시 각도입니다. 왼쪽 아래 기기를 끌면 움직입니다.',
  },
};
const en: typeof ko = {
  pitch: 'Up/down', roll: 'Level', yaw: 'Left/right',
  Up: 'up', Down: 'down', Left: 'left', Right: 'right', Cw: 'clockwise', Ccw: 'counterclockwise',
  now: (way, angle) => `${angle}°${way ? ' ' + way : ''}`,
  turn: (way, amount) => `turn ${amount}° ${way}`, fits: 'within limits',
  good: 'Ready to mount', bad: 'Adjust the angle', unknown: 'Checking',
  readings: 'Current angles',
  stage: '3D view of the device and its target. Drag to look around.',
  pad: 'Sample device control. Tilt with the arrow keys. Turn with Shift and left or right.',
  flat: 'This browser cannot show the 3D view. Use the numbers instead.',
  notes: {
    wait: 'Reading the angles.', off: 'Turn on the ignition to see the angles.', nosensor: 'The sensor could not be read.',
    shaky: 'The device is shaking. Hold it still.', learning: 'Measuring again while you drive.',
    parked: 'Use level ground. Left/right appears after you drive.', moved: 'Left/right appears after you drive.', live: '',
    sample: 'Sample angles. Drag the device at the lower left to move it.',
  },
};
const zh: typeof ko = {
  pitch: '上下', roll: '水平', yaw: '左右',
  Up: '向上', Down: '向下', Left: '向左', Right: '向右', Cw: '顺时针', Ccw: '逆时针',
  now: (way, angle) => `${way ?? ''}${angle}°`,
  turn: (way, amount) => `请${way}转 ${amount}°`, fits: '在范围内',
  good: '可以安装', bad: '请调整角度', unknown: '检查中',
  readings: '当前角度',
  stage: '设备与目标位置的 3D 视图。拖动可改变视角。',
  pad: '示例设备控制。用方向键倾斜，用 Shift 和左右键旋转。',
  flat: '此浏览器无法显示 3D 视图。请参考数字调整。',
  notes: {
    wait: '正在读取角度。', off: '启动车辆后显示角度。', nosensor: '无法读取传感器。',
    shaky: '设备在晃动。请保持不动。', learning: '正在行驶中重新测量。',
    parked: '请在平地调整。行驶后显示左右角度。', moved: '行驶后显示左右角度。', live: '',
    sample: '示例角度。拖动左下方的设备即可移动。',
  },
};
export const labels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
