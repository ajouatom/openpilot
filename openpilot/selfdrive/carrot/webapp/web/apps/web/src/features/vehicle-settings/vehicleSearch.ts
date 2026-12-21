import { vehicles, type Vehicle } from '@/entities/vehicle';

export const normalize = (value: string) => value.toLowerCase().replace(/[\s_–-]/g, '');

const counts = new Map<string, number>();
const index = vehicles.map((vehicle) => {
  counts.set(vehicle.maker, (counts.get(vehicle.maker) ?? 0) + 1);
  return { vehicle, id: normalize(vehicle.id), platform: normalize(vehicle.platform) };
});

export const makers = Array.from(counts.keys()).sort().map((name) => ({ name, count: counts.get(name) }));

export function searchVehicles(maker: string, term: string): Vehicle[] {
  const matches: Vehicle[] = [];
  for (const { vehicle, id, platform } of index) {
    if (maker && vehicle.maker !== maker) continue;
    if (id.includes(term) || platform.includes(term)) matches.push(vehicle);
  }
  return matches;
}
