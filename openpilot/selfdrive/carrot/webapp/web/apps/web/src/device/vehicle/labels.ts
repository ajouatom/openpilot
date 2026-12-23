import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';
import { stockEn, stockKo, stockZh } from '../../shared/lib/stock-copy/index.ts';
import { copy } from '../settings/labels.ts';

const ko = {
  ...copy.ko, clear: koShell.clear, dvPending: stockKo.dvPending,
  selected: '저장된 차량', fingerprint: '현재 인식된 플랫폼', none: '선택 안 함',
  makers: '제조사 목록', search: '차량명 또는 플랫폼 검색', empty: '일치하는 차량이 없습니다.',
  confirm: '이 차량을 저장할까요?', saved: '차량을 저장했습니다.',
  unmapped: '기기 목록에만 있는 차량으로, 직접 선택할 수 없습니다.',
  error: '차량 정보를 불러올 수 없습니다.', retry: '다시 시도', unsupported: '이 기기에서는 차량 선택을 지원하지 않습니다.',
};
type Labels = typeof ko;
const en: Labels = {
  ...copy.en, clear: enShell.clear, dvPending: stockEn.dvPending,
  selected: 'Saved vehicle', fingerprint: 'Detected platform', none: 'None selected',
  makers: 'All makes', search: 'Search by model or platform', empty: 'No matching vehicles.',
  confirm: 'Save this vehicle?', saved: 'Vehicle saved.',
  unmapped: 'Listed by the device. Manual selection is unavailable.',
  error: 'Could not load vehicle information.', retry: 'Retry', unsupported: 'Vehicle selection is unavailable on this device.',
};
const zh: Labels = {
  ...copy['zh-Hans'], clear: zhShell.clear, dvPending: stockZh.dvPending,
  selected: '已保存的车辆', fingerprint: '当前识别的平台', none: '未选择',
  makers: '全部品牌', search: '搜索车型或平台', empty: '没有匹配的车辆。',
  confirm: '要保存此车辆吗？', saved: '车辆已保存。',
  unmapped: '仅在设备列表中，无法手动选择。',
  error: '无法加载车辆信息。', retry: '重试', unsupported: '此设备不支持选择车辆。',
};
export const labels = { ko, en, 'zh-Hans': zh };
