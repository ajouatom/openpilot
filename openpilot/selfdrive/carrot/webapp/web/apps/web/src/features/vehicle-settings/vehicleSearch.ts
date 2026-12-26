import { vehicles } from '@/entities/vehicle';
import { createVehicleIndex, normalize } from '@/shared/lib/vehicle-search';

export { normalize };
export const { makers, searchVehicles } = createVehicleIndex(vehicles);
