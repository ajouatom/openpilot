import { cameraReset, deviceReset } from '../../shared/lib/calibration-copy/index.ts';
import type { PowerAction } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';

type Actions = Record<PowerAction, [title: string, verb: string, description: string]>;

const ko = {
  power: '전원', restore: '재빌드와 초기화', remove: '데이터 삭제',
  actions: {
    reboot: ['재부팅', '재시작', '기기를 다시 시작합니다.'],
    shutdown: ['전원 끄기', '끄기', '기기 전원을 끕니다.'],
    compile_restart: ['eGPU 모델 컴파일 및 재부팅', '재부팅', '재부팅 후 모델을 컴파일합니다. eGPU 전원을 켜 두세요.'],
    rebuild_all: ['전체 재빌드', '재빌드', '재부팅 후 openpilot을 다시 빌드합니다. 완료될 때까지 기기를 사용할 수 없습니다.'],
    reset_settings: ['Carrot 설정 초기화', '초기화', '이 차량에서 변경 가능한 Carrot 설정을 기본값으로 되돌립니다. 일부 설정은 재부팅 후 적용됩니다.'],
    reset_camera_calibration: [cameraReset.title.ko, '초기화', cameraReset.description.ko],
    reset_calibration: [deviceReset.title.ko, '초기화', deviceReset.description.ko],
    delete_videos: ['화면 녹화 삭제', '삭제', '저장된 화면 녹화 파일을 삭제합니다. 대시캠 구간은 유지됩니다.'],
    delete_logs: ['주행 로그와 대시캠 삭제', '삭제', '저장된 주행 로그와 대시캠 구간을 삭제합니다. 화면 녹화는 유지됩니다.'],
  } satisfies Actions,
  close: '닫기', cancel: '취소', disconnect: '기기 전원이 꺼지면 웹 연결이 끊깁니다.',
  irreversible: '이 작업은 되돌릴 수 없습니다.',
  unsupported: '이 기기에서는 이 작업을 지원하지 않습니다.', checking: '작업 대상을 확인하고 있습니다.',
  empty: '처리할 대상이 없습니다.', count: '대상', skipped: '제외', applied: '처리',
  pending: '처리 결과를 기다리고 있습니다.', complete: '작업을 완료했습니다.',
  requested: '기기에 요청을 보냈습니다. 기기에서 완료 여부를 확인하세요.',
  incomplete: '일부 항목이 제외되었거나 작업을 끝내지 못했습니다. 기기 상태를 확인하세요.',
  unknown: '처리 결과를 확인하지 못했습니다. 다시 실행하기 전에 기기 상태를 확인하세요.',
  conflict: '기기 상태가 바뀌었거나 지금은 실행할 수 없습니다. 작업 대상을 다시 확인하세요.',
  unavailable: '지금은 서비스를 사용할 수 없습니다. 다시 실행하기 전에 기기 상태를 확인하세요.',
  invalid: '요청이 올바르지 않습니다.', failed: '작업 대상을 확인하지 못했습니다.',
};

export type Labels = typeof ko;
export const labels: Record<Locale, Labels> = {
  ko,
  en: {
    power: 'Power', restore: 'Rebuild and reset', remove: 'Delete data',
    actions: {
      reboot: ['Reboot', 'Restart', 'Restart the device.'],
      shutdown: ['Power off', 'Shut down', 'Turn off the device.'],
      compile_restart: ['Reboot to compile the eGPU model', 'Reboot', 'The model will compile during startup. Keep the eGPU powered on.'],
      rebuild_all: ['Rebuild all', 'Rebuild', 'Reboot and rebuild openpilot. The device will be unavailable until the build finishes.'],
      reset_settings: ['Reset Carrot settings', 'Reset', 'Restore editable Carrot settings for this vehicle to their defaults. Some changes require a reboot.'],
      reset_camera_calibration: [cameraReset.title.en, 'Reset', cameraReset.description.en],
      reset_calibration: [deviceReset.title.en, 'Reset', deviceReset.description.en],
      delete_videos: ['Delete screen recordings', 'Delete', 'Delete saved screen recordings. Dashcam segments will be kept.'],
      delete_logs: ['Delete drive logs and dashcam segments', 'Delete', 'Delete saved drive logs and dashcam segments. Screen recordings will be kept.'],
    },
    close: 'Close', cancel: 'Cancel', disconnect: 'The web connection will close when the device powers down.',
    irreversible: 'This action cannot be undone.',
    unsupported: 'This device does not support this action.', checking: 'Checking what will change…',
    empty: 'No eligible items.', count: 'Items', skipped: 'Skipped', applied: 'Processed',
    pending: 'Waiting for the device…', complete: 'Action completed.',
    requested: 'Request sent. Check the device to confirm completion.',
    incomplete: 'Some items were skipped or the action did not finish. Check the device.',
    unknown: 'The outcome is unknown. Check the device before trying again.',
    conflict: 'The device state changed or the action is unavailable. Review the action again.',
    unavailable: 'The service is unavailable. Check the device before trying again.',
    invalid: 'Invalid request.', failed: 'Could not verify what will change.',
  },
  'zh-Hans': {
    power: '电源', restore: '重新构建与重置', remove: '删除数据',
    actions: {
      reboot: ['重启', '重启', '重新启动设备。'],
      shutdown: ['关机', '关机', '关闭设备电源。'],
      compile_restart: ['重启并编译 eGPU 模型', '重启', '设备将在启动时编译模型。请保持 eGPU 供电。'],
      rebuild_all: ['全部重新构建', '重新构建', '重启后重新构建 openpilot。完成前无法使用设备。'],
      reset_settings: ['重置 Carrot 设置', '重置', '将此车辆可更改的 Carrot 设置恢复为默认值。部分设置需重启后生效。'],
      reset_camera_calibration: [cameraReset.title['zh-Hans'], '重置', cameraReset.description['zh-Hans']],
      reset_calibration: [deviceReset.title['zh-Hans'], '重置', deviceReset.description['zh-Hans']],
      delete_videos: ['删除录屏', '删除', '删除已保存的录屏，保留行车记录片段。'],
      delete_logs: ['删除行驶日志和行车记录片段', '删除', '删除已保存的行驶日志和行车记录片段，保留录屏。'],
    },
    close: '关闭', cancel: '取消', disconnect: '设备关闭时，网页连接将断开。',
    irreversible: '此操作无法撤销。',
    unsupported: '此设备不支持该操作。', checking: '正在检查操作范围…',
    empty: '没有可处理的项目。', count: '目标', skipped: '已排除', applied: '已处理',
    pending: '正在等待设备响应…', complete: '操作已完成。',
    requested: '请求已发送。请在设备上确认操作是否完成。',
    incomplete: '部分项目已跳过或操作未完成。请检查设备状态。',
    unknown: '无法确认操作结果。再次尝试前请检查设备状态。',
    conflict: '设备状态已更改或当前无法执行操作。请重新检查操作范围。',
    unavailable: '服务暂不可用。再次尝试前请检查设备状态。',
    invalid: '请求无效。', failed: '无法确认操作范围。',
  },
};
