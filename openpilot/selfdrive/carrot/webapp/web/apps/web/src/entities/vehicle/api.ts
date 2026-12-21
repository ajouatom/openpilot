import docs from '../../../../../catalog/vehicles.json';
import { vehicleMaker } from '../../../../../catalog/maker';

export interface Vehicle {
  id: string;
  name: string;
  maker: string;
  brand: string;
  platform: string;
}

// id is the exact CarSelected3 line. Only the display label uses an en dash.
const vehicles: readonly Vehicle[] = Object.entries(docs).map(([id, [brand, platform]]) => ({
  id,
  name: id.replace(/(\d{4})-(\d{2,4})/g, '$1–$2'),
  maker: vehicleMaker(id, platform),
  brand,
  platform,
}));

export const vehicleGateway = {
  listVehicles: () => vehicles,
  defaultVehicleId: () => 'Hyundai Sonata 2020-23',
};
