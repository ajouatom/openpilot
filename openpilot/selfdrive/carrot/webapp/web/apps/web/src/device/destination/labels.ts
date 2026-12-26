import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  title: '목적지', resultList: '검색 결과', choose: '{name} · 목적지로 설정', direct: '직선 {distance}',
  external: '외부 내비 안내 중', queued: '대기 중인 목적지', priority: '외부 안내가 끝나면 선택한 목적지로 안내합니다.',
  fees: 'Mapbox 요금 안내',
  unsupported: '이 기기는 목적지 조회를 지원하지 않습니다.', readOnly: '목적지를 조회만 할 수 있습니다.',
  loading: '목적지를 불러오는 중…', loadError: '목적지를 불러오지 못했습니다.', retry: '다시 불러오기',
  search: '목적지 검색', hint: '장소 또는 주소', clear: '검색어 지우기', submit: '검색', searching: '검색 중…',
  invalid: '검색어를 2~200자로 입력하세요.', results: '검색 결과 {count}개', empty: '일치하는 장소가 없습니다.',
  missing: '목적지 검색과 지도를 사용하려면 Mapbox 키를 설정하세요.', setup: 'Mapbox 키 설정',
  rejected: 'Mapbox가 공개 토큰을 거부했습니다. 토큰과 권한을 확인하세요.',
  rate_limited: '요청 한도에 도달했습니다. 잠시 후 다시 검색하세요.',
  offline: 'Mapbox에 연결할 수 없습니다.', unavailable: '지금은 장소를 검색할 수 없습니다.',
  corrupt: '저장된 목적지를 읽을 수 없습니다.', remove: '목적지 삭제',
  clearAll: '이전 목적지와 경유지가 모두 삭제됩니다.',
  current: '현재 목적지', cancel: '목적지 취소', session: '새 목적지는 이번 주행에만 적용됩니다.',
  waypoints: '저장된 경유지', clearStops: '경유지 삭제', clearedStops: '경유지를 삭제했습니다.',
  confirm: '저장된 경유지가 모두 삭제됩니다.', proceed: '계속', keep: '돌아가기',
  saving: '목적지를 변경하는 중…', saved: '목적지를 저장했습니다.', cancelled: '목적지를 취소했습니다.',
  conflict: '다른 곳에서 목적지나 경유지를 변경했습니다. 현재 상태를 확인하세요.',
  unknown: '변경 여부를 확인할 수 없습니다. 현재 상태를 확인하세요.',
  costs: '지도 이용 요금 및 안내 우선순위',
  info: 'Mapbox 지도 표시, 검색, 경로 계산이 무료 한도를 넘으면 요금이 발생할 수 있습니다. 외부 내비 안내가 우선이며, 이때도 지도 표시가 사용량에 포함됩니다.',
  preview: '기기 지도 미리보기', waiting: '지도를 기다리는 중입니다.', offroad: '주행 중에 지도를 볼 수 있습니다.',
  route: '경로를 기다리는 중입니다.', position: 'GPS 위치를 기다리는 중입니다.',
  instruction: '경로 안내를 기다리는 중입니다.', tiles: '지도 데이터를 불러오는 중입니다.',
  slow: '지도 업데이트가 지연되고 있습니다.', stale: '지도가 만료되었습니다. 새 지도를 기다리는 중입니다.',
  mapError: '지도를 불러올 수 없습니다.',
};

const en: typeof ko = {
  title: 'Destination', resultList: 'Search results', choose: 'Set {name} as destination', direct: '{distance} direct',
  external: 'External navigation active', queued: 'Queued destination',
  priority: 'Guidance to your selection will start when external guidance ends.',
  fees: 'Mapbox fees',
  unsupported: 'This device does not support destinations.', readOnly: 'Destinations are read-only.',
  loading: 'Loading destination…', loadError: 'Could not load the destination.', retry: 'Reload',
  search: 'Search destinations', hint: 'Where to?', clear: 'Clear search', submit: 'Search', searching: 'Searching…',
  invalid: 'Enter 2 to 200 characters.', results: 'Search results ({count})', empty: 'No matching places.',
  missing: 'Set up a Mapbox key to search for places and view the map.', setup: 'Set up Mapbox key',
  rejected: 'Mapbox rejected the public token. Check the token and its permissions.',
  rate_limited: 'Request limit reached. Try searching again later.',
  offline: 'Could not connect to Mapbox.', unavailable: 'Place search is currently unavailable.',
  corrupt: 'Could not read the saved destination.', remove: 'Clear destination',
  clearAll: 'This will clear the previous destination and all waypoints.',
  current: 'Current destination', cancel: 'Cancel destination', session: 'A new destination applies only to this drive.',
  waypoints: 'Saved waypoints', clearStops: 'Clear waypoints', clearedStops: 'Waypoints cleared.',
  confirm: 'This will remove all saved waypoints.', proceed: 'Continue', keep: 'Go back',
  saving: 'Updating destination…', saved: 'Destination saved.', cancelled: 'Destination cancelled.',
  conflict: 'The destination or waypoints changed elsewhere. Check the current settings.',
  unknown: 'Could not confirm the change. Check the current destination.',
  costs: 'Map fees and navigation priority',
  info: 'Mapbox may charge for map views, searches and routing beyond free limits. External navigation takes priority. Displaying the map still counts toward usage.',
  preview: 'Device map preview', waiting: 'Waiting for the map.', offroad: 'The map is available during a drive.',
  route: 'Waiting for a route.', position: 'Waiting for a GPS position.',
  instruction: 'Waiting for directions.', tiles: 'Loading map data.',
  slow: 'Map updates are delayed.', stale: 'Map expired. Waiting for a new preview.',
  mapError: 'Could not load the map.',
};

const zh: typeof ko = {
  title: '目的地', resultList: '搜索结果', choose: '将{name}设为目的地', direct: '直线 {distance}',
  external: '外部导航中', queued: '待导航目的地', priority: '外部导航结束后将开始前往所选目的地的导航。',
  fees: 'Mapbox 费用',
  unsupported: '此设备不支持目的地功能。', readOnly: '只能查看目的地。',
  loading: '正在加载目的地…', loadError: '无法加载目的地。', retry: '重新加载',
  search: '搜索目的地', hint: '地点或地址', clear: '清除搜索', submit: '搜索', searching: '正在搜索…',
  invalid: '请输入 2 至 200 个字符。', results: '搜索结果（{count}）', empty: '未找到匹配的地点。',
  missing: '请先设置 Mapbox 密钥，再搜索地点并查看地图。', setup: '设置 Mapbox 密钥',
  rejected: 'Mapbox 拒绝了公开令牌。请检查令牌及其权限。',
  rate_limited: '已达到请求上限，请稍后再搜索。',
  offline: '无法连接到 Mapbox。', unavailable: '暂时无法搜索地点。',
  corrupt: '无法读取已保存的目的地。', remove: '清除目的地',
  clearAll: '此操作会清除之前的目的地和所有途经点。',
  current: '当前目的地', cancel: '取消目的地', session: '新目的地仅适用于本次行程。',
  waypoints: '已保存的途经点', clearStops: '清除途经点', clearedStops: '已清除途经点。',
  confirm: '此操作会删除所有已保存的途经点。', proceed: '继续', keep: '返回',
  saving: '正在更新目的地…', saved: '目的地已保存。', cancelled: '已取消目的地。',
  conflict: '目的地或途经点已在其他地方更改。请查看当前设置。',
  unknown: '无法确认更改是否生效。请查看当前目的地。',
  costs: '地图费用与导航优先级',
  info: '地图显示、搜索和路线规划超出免费额度后，Mapbox 可能会收费。外部导航优先，此时显示地图仍计入用量。',
  preview: '设备地图预览', waiting: '正在等待地图。', offroad: '行驶时可以查看地图。',
  route: '正在等待路线。', position: '正在等待 GPS 定位。',
  instruction: '正在等待导航指引。', tiles: '正在加载地图数据。',
  slow: '地图更新延迟。', stale: '地图已过期，正在等待新预览。',
  mapError: '无法加载地图。',
};

export const labels = { ko, en, 'zh-Hans': zh } satisfies Record<Locale, typeof ko>;

const formats = new Map<string, Intl.NumberFormat>();
function format(locale: Locale, unit: 'meter' | 'kilometer', maximumFractionDigits: number) {
  const key = locale + unit + maximumFractionDigits;
  let value = formats.get(key);
  if (!value) formats.set(key, value = new Intl.NumberFormat(locale, { style: 'unit', unit, maximumFractionDigits }));
  return value;
}

/** A straight line, labelled as one. Undefined when the device has no usable position. */
export function directDistance(locale: Locale, meters?: number | null) {
  if (meters == null) return;
  const text = meters < 1000 ? format(locale, 'meter', 0).format(Math.round(meters / 10) * 10)
    : format(locale, 'kilometer', meters < 100_000 ? 1 : 0).format(meters / 1000);
  return labels[locale].direct.replace('{distance}', text);
}
