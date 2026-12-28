import { createMemo, createSignal } from 'solid-js';
import { vehicleGateway, type Vehicle } from './api';

const VEHICLE_STORAGE_KEY = 'cw-web-vehicle-v1';
const vehicles = vehicleGateway.listVehicles();

function readInitialVehicleId(): string {
  try {
    const saved = localStorage.getItem(VEHICLE_STORAGE_KEY);
    if (saved === 'camry-2018') return 'Toyota Camry 2018-20';
    // A legacy EV6 label lacks the HDA variant. Do not infer its platform.
    if (saved && vehicles.some((vehicle) => vehicle.id === saved)) return saved;
  } catch {
    // Storage can be unavailable.
  }
  return vehicleGateway.defaultVehicleId();
}

const [currentVehicleId, setCurrentVehicleIdSignal] = createSignal(readInitialVehicleId());
const currentVehicle = createMemo<Vehicle>(
  () => vehicles.find((vehicle) => vehicle.id === currentVehicleId()) ?? vehicles[0],
);

export { currentVehicle, currentVehicleId, vehicles };

export function setVehicle(id: string): void {
  if (!vehicles.some((vehicle) => vehicle.id === id)) return;
  setCurrentVehicleIdSignal(id);
  try {
    localStorage.setItem(VEHICLE_STORAGE_KEY, id);
  } catch {
    // Preference simply won't persist.
  }
}
