import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';
import { stockEn, stockKo, stockZh } from '../../shared/lib/stock-copy/index.ts';
import { copy } from '../settings/labels.ts';

const ko = {
  ...copy.ko, clear: koShell.clear, dvPending: stockKo.dvPending,
  title: '차량', selected: '현재 차량',
  makers: '제조사 목록', search: '차량 이름 검색', empty: '일치하는 차량이 없습니다.', apply: '적용',
  confirm: '이 차량을 저장할까요?', replace: (name: string) => `현재 차량은 ${name}입니다. 선택한 차량으로 변경할까요?`,
  saved: '차량을 저장했습니다.', restarting: '기기를 다시 시작합니다.', later: '나중에', reboot: '다시 시작',
  rebootPrompt: '차량을 저장했습니다. 지금 기기를 다시 시작할까요?',
  unmapped: '기기 목록에만 있는 차량으로, 직접 선택할 수 없습니다.',
  error: '차량 정보를 불러올 수 없습니다.', retry: '다시 시도', unsupported: '이 기기에서는 차량 선택을 지원하지 않습니다.',
};
type Labels = typeof ko;
const en: Labels = {
  ...copy.en, clear: enShell.clear, dvPending: stockEn.dvPending,
  title: 'Vehicle', selected: 'Current vehicle',
  makers: 'All makes', search: 'Search vehicles', empty: 'No matching vehicles.', apply: 'Apply',
  confirm: 'Save this vehicle?', replace: name => `Replace the current vehicle (${name}) with this model?`,
  saved: 'Vehicle saved.', restarting: 'Restarting the device.', later: 'Later', reboot: 'Restart',
  rebootPrompt: 'Vehicle saved. Restart the device now?',
  unmapped: 'Listed by the device. Manual selection is unavailable.',
  error: 'Could not load vehicle information.', retry: 'Retry', unsupported: 'Vehicle selection is unavailable on this device.',
};
const zh: Labels = {
  ...copy['zh-Hans'], clear: zhShell.clear, dvPending: stockZh.dvPending,
  title: '车辆', selected: '当前车辆',
  makers: '全部品牌', search: '搜索车辆名称', empty: '没有匹配的车辆。', apply: '应用',
  confirm: '要保存此车辆吗？', replace: name => `将当前车辆（${name}）更改为此车型吗？`,
  saved: '车辆已保存。', restarting: '正在重启设备。', later: '稍后', reboot: '重启',
  rebootPrompt: '已保存车辆。现在重启设备吗？',
  unmapped: '仅在设备列表中，无法手动选择。',
  error: '无法加载车辆信息。', retry: '重试', unsupported: '此设备不支持选择车辆。',
};
export const labels = { ko, en, 'zh-Hans': zh };
