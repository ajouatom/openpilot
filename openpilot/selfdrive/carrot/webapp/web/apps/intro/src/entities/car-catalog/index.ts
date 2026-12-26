import vehicles from '../../../../../catalog/vehicles.json';
import { vehicleMaker } from '../../../../../catalog/maker';

/** Supported-vehicle catalog (mock for the playground template). */
export interface CarModel {
  readonly fullName: string;
  readonly maker: string;
  readonly name: string;
}

export interface CarCatalog {
  readonly makers: Readonly<Record<string, readonly CarModel[]>>;
}

export const HKG_MAKERS: ReadonlySet<string> = new Set(['Hyundai', 'Kia', 'Genesis']);

function displayName(fullName: string, maker: string): string {
  const prefix = `${maker} `;
  if (fullName.startsWith(prefix)) return fullName.slice(prefix.length).trim();
  return fullName.trim();
}

function buildCatalog(raw: typeof vehicles): CarCatalog {
  const makers: Record<string, CarModel[]> = {};
  for (const [fullName, [, platform]] of Object.entries(raw)) {
    const maker = vehicleMaker(fullName, platform);
    (makers[maker] ??= []).push({ fullName, maker, name: displayName(fullName, maker) });
  }
  return { makers };
}

export const CAR_CATALOG: CarCatalog = buildCatalog(vehicles);

export const ALL_MODELS: readonly CarModel[] = Object.values(CAR_CATALOG.makers).flat();

export function isHkgMaker(maker: string | undefined | null): boolean {
  return Boolean(maker && HKG_MAKERS.has(maker));
}
