import { createSignal } from 'solid-js';
import { locale, type Locale } from '@/shared/i18n';
import { readWebMock } from '@/shared/lib';
export { DestinationPlan } from './DestinationPlan';

type LocalText = Record<Locale, string>;
export interface Destination {
  id: string;
  name: LocalText;
  address: LocalText;
  latitude: number;
  longitude: number;
  distanceKm: number;
  etaMin: number;
  /** Screen coordinates and route on the illustrative city plan, not GPS geometry. */
  point: [number, number];
  route: string;
}

function labels(ko: string, en: string, zh: string): LocalText {
  return { ko, en, 'zh-Hans': zh };
}

export const destinations: readonly Destination[] = [
  {
    id: 'station', name: labels('서울역', 'Seoul Station', '首尔站'),
    address: labels('서울 용산구 한강대로 405', '405 Hangang-daero, Yongsan-gu, Seoul', '首尔市龙山区汉江大路405号'),
    latitude: 37.5547, longitude: 126.9707, distanceKm: 2.4, etaMin: 11,
    point: [91, 334], route: 'M310 240 L222 246 L166 280 L91 334',
  },
  {
    id: 'city', name: labels('서울시청', 'Seoul City Hall', '首尔市厅'),
    address: labels('서울 중구 세종대로 110', '110 Sejong-daero, Jung-gu, Seoul', '首尔市中区世宗大路110号'),
    latitude: 37.5663, longitude: 126.9779, distanceKm: 1.1, etaMin: 6,
    point: [188, 189], route: 'M310 240 L304 181 L188 189',
  },
  {
    id: 'gate', name: labels('광화문', 'Gwanghwamun', '光化门'),
    address: labels('서울 종로구 사직로 161', '161 Sajik-ro, Jongno-gu, Seoul', '首尔市钟路区社稷路161号'),
    latitude: 37.576, longitude: 126.9769, distanceKm: 2.8, etaMin: 13,
    point: [178, 64], route: 'M310 240 L304 181 L188 189 L178 64',
  },
  {
    id: 'tower', name: labels('N서울타워', 'N Seoul Tower', 'N首尔塔'),
    address: labels('서울 용산구 남산공원길 105', '105 Namsangongwon-gil, Yongsan-gu, Seoul', '首尔市龙山区南山公园街105号'),
    latitude: 37.5512, longitude: 126.9882, distanceKm: 3.6, etaMin: 17,
    point: [403, 349], route: 'M310 240 L388 234 L399 282 Q448 327 403 349',
  },
  {
    id: 'east', name: labels('동대문', 'Dongdaemun', '东大门'),
    address: labels('서울 종로구 종로 288', '288 Jong-ro, Jongno-gu, Seoul', '首尔市钟路区钟路288号'),
    latitude: 37.5712, longitude: 127.0096, distanceKm: 3.1, etaMin: 14,
    point: [532, 104], route: 'M310 240 L304 181 L538 165 L532 104',
  },
];

const mock: ReturnType<typeof readWebMock> & { mapboxConfigured?: boolean; externalNavigation?: boolean } = readWebMock();
export const [mapboxConfigured, setMapboxConfigured] = createSignal(mock.mapboxConfigured !== false);
export const [externalNavigation, setExternalNavigation] = createSignal(mock.externalNavigation === true);
// Kept in memory for this mock drive only. Never persist addresses or credentials.
export const [currentDestination, setCurrentDestination] = createSignal<Destination | null>(null);
export function activeDestination(): Destination | null {
  return externalNavigation() ? destinations.find((place) => place.id === 'east') ?? null : currentDestination();
}
export function clearDestination(): void {
  setCurrentDestination(null);
}
export function destinationName(place: Destination): string {
  return place.name[locale()];
}

function normalize(text: string) {
  return text.normalize('NFKC').toLowerCase().replace(/[\s,.-]+/g, '');
}

export function searchDestinations(query: string): Destination[] {
  const term = normalize(query);
  if (!term) return [];
  return destinations.filter((place) =>
    [...Object.values(place.name), ...Object.values(place.address)].some((label) => normalize(label).includes(term))
  ).slice(0, 5);
}
