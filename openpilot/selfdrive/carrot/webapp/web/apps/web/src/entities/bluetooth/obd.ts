export const modules = Array.from({ length: 32 }, (_, index) => ({
  name: `M${String(index + 1).padStart(2, '0')}`,
  temperature: 22 + (index % 4),
  health: 99.9 - (index % 6) / 10,
  cells: Array.from({ length: 6 }, (_, cell) => 3910 + ((index + cell * 3) % 15)),
}));

export const ecuSamples = [
  { name: '7E4 · BMS', values: [['0101', 'SOC 76.5%'], ['0105', 'SOH 99.6%']] },
  { name: '7E0 · ECM', values: [['010C', '780 rpm'], ['010D', '0 km/h']] },
];
export const standardSample = [['01 0D', '0 km/h'], ['01 42', '13.8 V'], ['01 46', '24 °C']];
export const moduleSample = [['BMS', 'DEMO-BMS-01'], ['VCU', 'DEMO-VCU-02'], ['ECM', 'DEMO-ECM-03']];
