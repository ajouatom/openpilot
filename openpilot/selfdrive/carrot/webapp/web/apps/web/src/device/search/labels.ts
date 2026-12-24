import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  menus: '메뉴', records: '주행 기록·녹화', categories: '설정 카테고리', settings: '설정 항목',
  loading: '검색 목록을 불러오는 중…', found: (n: number) => `검색 결과 ${n}개 표시`, count: (n: number) => `${n}개 항목`,
};
const en: typeof ko = {
  menus: 'Menu', records: 'Trips and recordings', categories: 'Settings categories', settings: 'Settings',
  loading: 'Loading search results…', found: n => `Results shown: ${n}`, count: n => n === 1 ? '1 setting' : `${n} settings`,
};
const zh: typeof ko = {
  menus: '菜单', records: '行程和录屏', categories: '设置分类', settings: '设置项',
  loading: '正在加载搜索结果…', found: n => `显示 ${n} 条结果`, count: n => `${n} 个设置项`,
};
export const labels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
