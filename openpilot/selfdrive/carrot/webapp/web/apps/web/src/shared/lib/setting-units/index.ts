interface UnitSpec {
  displayUnit: string | null;
  min: number | null;
  max: number | null;
  step: number;
  unitSentinels?: readonly number[];
}

const units: Record<string, string> = {
  percent: '%', speedKph: 'km/h', speedSelected: 'km/h', distanceCm: 'cm', distanceM: 'm',
  timeMs: 'ms', timeSec: 's', timeMin: 'min', degree: 'deg',
};
export function settingUnitsFor(item: UnitSpec, metric: boolean | null) {
  const kind = item.displayUnit ?? '';
  let unit = units[kind] ?? '';
  let divisor = 1;
  let precision = 4;
  if (metric === null && kind === 'speedSelected') unit = '';
  if (metric === false) {
    if (kind === 'speedKph') { unit = 'mph'; divisor = 1.609344; precision = 2; }
    if (kind === 'speedSelected') unit = 'mph';
    if (kind === 'distanceCm') { unit = 'ft'; divisor = 30.48; }
    if (kind === 'distanceM') {
      const miles = Math.max(Math.abs(item.min ?? 0), Math.abs(item.max ?? 0)) >= 1609.344;
      unit = miles ? 'mi' : 'ft';
      divisor = miles ? 1609.344 : 0.3048;
      precision = miles ? 5 : 3;
    }
  }
  const sentinel = (v: number) => item.unitSentinels?.includes(v) ?? false;
  const display = (v: number) => sentinel(v) || divisor === 1 ? v : Number((v / divisor).toFixed(precision));
  const raw = (v: number) => sentinel(v) || divisor === 1 ? v : Math.round(v * divisor);
  // One foot rounds back to the same whole metre. Move at least one raw unit.
  const step = unit === 'mi' ? 0.01 : divisor < 1 ? display(1) : item.step < 1 ? item.step : 1;
  return { unit, display, raw, sentinel, step, converted: divisor !== 1 };
}
