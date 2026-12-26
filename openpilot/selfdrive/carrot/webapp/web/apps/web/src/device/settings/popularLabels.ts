const ko = {
  tabs: '설정 상세 정보 섹션', title: '내 차종 인기값', active: '현재 적용됨', description: '설명', popular: '인기값', history: '이력',
  common: '많이 쓰는 값', sample: '전체 {count}대', count: '{count}대', fetched: '최근 업데이트: {time}', refresh: '새로고침',
  empty: '표시할 인기값 데이터가 없습니다.', noVehicle: '차량을 선택하면 인기값을 볼 수 있습니다.',
  unavailable: '인기값을 불러오지 못했습니다.', stale: '새로고침에 실패해 이전 값을 표시합니다.',
  share: '설정 전송 후 새로고침', shared: '설정을 전송했습니다.', rejected: '설정을 전송하지 못했습니다.',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  tabs: 'Setting detail sections', title: 'Popular for my vehicle', active: 'Active', description: 'Description', popular: 'Popular', history: 'History',
  common: 'Most used', sample: '{count} vehicles in total', count: '{count} cars', fetched: 'Last updated: {time}', refresh: 'Refresh',
  empty: 'No popular-value data available yet.', noVehicle: 'Select a vehicle to see popular values.',
  unavailable: 'Could not load popular values.', stale: 'Refresh failed. Showing previous values.',
  share: 'Send settings and refresh', shared: 'Settings sent.', rejected: 'Could not send settings.',
};
const zh: Copy = {
  tabs: '设置详情分区', title: '同车型热门值', active: '当前使用', description: '说明', popular: '热门值', history: '历史',
  common: '常用值', sample: '共 {count} 辆', count: '{count} 辆', fetched: '最近更新：{time}', refresh: '刷新',
  empty: '暂无热门值数据。', noVehicle: '选择车辆即可查看热门值。',
  unavailable: '无法加载热门值。', stale: '刷新失败，显示上次的值。',
  share: '发送设置并刷新', shared: '已发送设置。', rejected: '无法发送设置。',
};
export const popularCopy = { ko, en, 'zh-Hans': zh };
