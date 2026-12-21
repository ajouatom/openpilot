const ko = {
  tabs: '설정 상세 정보', description: '설명', popular: '인기값', history: '이력',
  sample: '표본 {count}대', count: '{count}대', fetched: '조회 {time}', refresh: '새로고침',
  empty: '이 설정에 집계된 값이 없습니다.', noVehicle: '차량을 선택하면 인기값을 볼 수 있습니다.',
  unavailable: '인기값을 불러오지 못했습니다.', stale: '새로고침에 실패해 이전 값을 표시합니다.',
  share: '설정 전송 후 새로고침', shared: '설정을 전송했습니다.', rejected: '설정을 전송하지 못했습니다.',
  parked: '주차 후 다시 시도해 주세요.', selected: '저장하면 선택한 값이 적용됩니다.',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  tabs: 'Setting details', description: 'Description', popular: 'Popular', history: 'History',
  sample: 'Sample · {count}', count: '{count}', fetched: 'Checked {time}', refresh: 'Refresh',
  empty: 'No data for this setting yet.', noVehicle: 'Select a vehicle to see popular values.',
  unavailable: 'Could not load popular values.', stale: 'Refresh failed. Showing previous values.',
  share: 'Send settings and refresh', shared: 'Settings sent.', rejected: 'Could not send settings.',
  parked: 'Try again when parked.', selected: 'Save to apply the selected value.',
};
const zh: Copy = {
  tabs: '设置详情', description: '说明', popular: '热门值', history: '历史',
  sample: '样本 {count} 辆', count: '{count} 辆', fetched: '查询于 {time}', refresh: '刷新',
  empty: '此设置暂无统计数据。', noVehicle: '选择车辆即可查看热门值。',
  unavailable: '无法加载热门值。', stale: '刷新失败，显示上次的值。',
  share: '发送设置并刷新', shared: '已发送设置。', rejected: '无法发送设置。',
  parked: '请停车后重试。', selected: '保存后应用所选值。',
};
export const popularCopy = { ko, en, 'zh-Hans': zh };
