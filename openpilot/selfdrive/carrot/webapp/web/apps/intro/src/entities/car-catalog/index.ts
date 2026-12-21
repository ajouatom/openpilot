import makers from './makers.json';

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
  const parts = fullName.split(' ');
  return parts.length > 1 ? parts.slice(1).join(' ').trim() : fullName.trim();
}

function buildCatalog(raw: Readonly<Record<string, readonly string[]>>): CarCatalog {
  const makers: Record<string, CarModel[]> = {};
  for (const maker of Object.keys(raw).sort((a, b) => a.localeCompare(b))) {
    makers[maker] = (raw[maker] ?? []).map((fullName) => ({
      fullName,
      maker,
      name: displayName(fullName, maker),
    }));
  }
  return { makers };
}

export const CAR_CATALOG: CarCatalog = buildCatalog(makers);

export const ALL_MODELS: readonly CarModel[] = Object.values(CAR_CATALOG.makers).flat();

export function isHkgMaker(maker: string | undefined | null): boolean {
  return Boolean(maker && HKG_MAKERS.has(maker));
}
