import { vehicleMaker } from '../../../../../../catalog/maker';

export const normalize = (value: string) => value.toLowerCase().replace(/[\s_–-]/g, '');

interface Model {
  name: string;
  platform?: string | null;
}

// The device sends the exact CarSelected3 line. Only normalize its search key.
export function createVehicleIndex<T extends Model>(vehicles: readonly T[]) {
  const counts = new Map<string, number>();
  const index = vehicles.map(vehicle => {
    const maker = vehicleMaker(vehicle.name, vehicle.platform);
    counts.set(maker, (counts.get(maker) ?? 0) + 1);
    const title = vehicle.name.startsWith(maker + ' ') ? vehicle.name : maker + ' ' + vehicle.name;
    return { vehicle, maker, name: normalize(title), platform: normalize(vehicle.platform ?? '') };
  });
  const makers = Array.from(counts.keys()).sort().map(name => ({ name, count: counts.get(name)! }));

  function searchVehicles(maker: string, term: string): T[] {
    const matches: T[] = [];
    for (const entry of index) {
      if (maker && entry.maker !== maker) continue;
      if (entry.name.includes(term) || entry.platform.includes(term)) matches.push(entry.vehicle);
    }
    return matches;
  }
  return { makers, searchVehicles };
}
