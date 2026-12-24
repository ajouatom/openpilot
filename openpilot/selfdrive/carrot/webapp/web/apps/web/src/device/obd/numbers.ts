import type { ObdStatus } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';

export type Words = readonly [ko: string, en: string, zh: string];
export type Metric = { key: string; label: string; value: string; unit: string };

export function local(text: Words, locale: Locale) {
  return text[locale === 'ko' ? 0 : locale === 'en' ? 1 : 2];
}

const formats = new Map<string, Intl.NumberFormat>();

export function formatNumber(value: number | null | undefined, locale: Locale, digits = 0): string {
  if (value == null || !Number.isFinite(value)) return '—';
  const key = locale + digits;
  let format = formats.get(key);
  if (!format) {
    format = new Intl.NumberFormat(locale, { minimumFractionDigits: digits, maximumFractionDigits: digits });
    formats.set(key, format);
  }
  return format.format(value);
}

type Field = [key: string, label: Words, unit: string, digits: number, cell?: string];
const common: Field[] = [
  ['indoorTemp', ['실내 온도', 'Cabin temperature', '车内温度'], '°C', 1],
  ['outdoorTemp', ['외기 온도', 'Outside temperature', '车外温度'], '°C', 1],
];
const ev: Field[] = [
  ['socBms', ['SOC (BMS)', 'SOC (BMS)', '电量 (BMS)'], '%', 1],
  ['socDisplay', ['SOC (표시)', 'Displayed SOC', '显示电量'], '%', 1],
  ['soh', ['SOH', 'SOH', '电池健康度'], '%', 1],
  ['packVoltage', ['팩 전압', 'Pack voltage', '电池包电压'], 'V', 1],
  ['packCurrent', ['팩 전류', 'Pack current', '电池包电流'], 'A', 1],
  ['packPower', ['팩 출력', 'Pack power', '电池包功率'], 'kW', 2],
  ['availChargePower', ['충전 가능 출력', 'Available charge power', '可用充电功率'], 'kW', 2],
  ['availDischargePower', ['방전 가능 출력', 'Available discharge power', '可用放电功率'], 'kW', 2],
  ['requestedChargeCurrent', ['요청 충전 전류', 'Requested charge current', '请求充电电流'], 'A', 1],
  ['remainingEnergy', ['잔여 에너지', 'Remaining energy', '剩余能量'], 'kWh', 2],
  ['battTempMax', ['배터리 최고 온도', 'Max battery temperature', '电池最高温度'], '°C', 0],
  ['battTempMin', ['배터리 최저 온도', 'Min battery temperature', '电池最低温度'], '°C', 0],
  ['battHeaterTemp', ['배터리 히터', 'Battery heater', '电池加热器'], '°C', 0],
  ['cellVoltageMax', ['셀 최고 전압', 'Max cell voltage', '最高单体电压'], 'V', 2, 'cellVoltageMaxNo'],
  ['cellVoltageMin', ['셀 최저 전압', 'Min cell voltage', '最低单体电压'], 'V', 2, 'cellVoltageMinNo'],
  ['cumEnergyCharged', ['누적 충전 에너지', 'Energy charged', '累计充电能量'], 'kWh', 1],
  ['cumEnergyDischarged', ['누적 방전 에너지', 'Energy discharged', '累计放电能量'], 'kWh', 1],
  ['cumChargeAh', ['누적 충전량', 'Total charge', '累计充电量'], 'Ah', 1],
  ['cumDischargeAh', ['누적 방전량', 'Total discharge', '累计放电量'], 'Ah', 1],
  ['operatingHours', ['운행 시간', 'Operating time', '运行时间'], 'h', 1],
  ['isolationKohm', ['절연 저항', 'Isolation resistance', '绝缘电阻'], 'kΩ', 0],
  ['auxBatteryVoltage', ['보조 배터리 전압', 'Auxiliary battery voltage', '辅助电池电压'], 'V', 1],
  ['motorRpmFront', ['앞 모터 회전수', 'Front motor speed', '前电机转速'], 'rpm', 0],
  ['motorRpmRear', ['뒤 모터 회전수', 'Rear motor speed', '后电机转速'], 'rpm', 0],
  ['motorTorque', ['모터 토크', 'Motor torque', '电机扭矩'], 'N·m', 1],
  ['dcLinkVoltage', ['DC 링크 전압', 'DC link voltage', '直流母线电压'], 'V', 1],
  ['inverterCapVoltage', ['인버터 커패시터 전압', 'Inverter capacitor voltage', '逆变器电容电压'], 'V', 0],
  ['mcuTemp', ['MCU 온도', 'MCU temperature', 'MCU 温度'], '°C', 1],
];
const ice: Field[] = [
  ['engineRpm', ['엔진 회전수', 'Engine speed', '发动机转速'], 'rpm', 0],
  ['engineLoad', ['엔진 부하', 'Engine load', '发动机负荷'], '%', 1],
  ['coolantTemp', ['냉각수 온도', 'Coolant temperature', '冷却液温度'], '°C', 0],
  ['intakeAirTemp', ['흡기 온도', 'Intake air temperature', '进气温度'], '°C', 0],
  ['fuelLevel', ['연료 잔량', 'Fuel level', '剩余燃油'], '%', 1],
  ['controlModuleVoltage', ['제어 모듈 전압', 'Control module voltage', '控制模块电压'], 'V', 2],
  ['ambientAirTemp', ['외기 온도 (엔진)', 'Ambient air (engine)', '环境温度（发动机）'], '°C', 0],
];

export function liveMetrics({ profile, values }: Pick<ObdStatus, 'profile' | 'values'>, locale: Locale): Metric[] {
  if (!Object.values(values).some(Number.isFinite)) return [];
  const selected = profile === 'ice' ? ice : profile === 'ev' ? ev : [...ev, ...ice];
  return [...selected, ...common]
    .filter(([key]) => profile === 'ice' || profile === 'ev' || Number.isFinite(values[key]))
    .map(([key, name, unit, digits, cell]) => {
      const no = cell && values[cell];
      const label = local(name, locale) + (no && no > 0 ? ' (#' + no + ')' : '');
      return { key, label, value: formatNumber(values[key], locale, digits), unit };
    });
}

const wheels: Words[] = [
  ['왼쪽 앞 타이어', 'Front left tire', '左前轮'], ['오른쪽 앞 타이어', 'Front right tire', '右前轮'],
  ['왼쪽 뒤 타이어', 'Rear left tire', '左后轮'], ['오른쪽 뒤 타이어', 'Rear right tire', '右后轮'],
];

export function tireMetrics({ tires }: Pick<ObdStatus, 'tires'>, locale: Locale): Metric[] {
  return tires.slice(0, wheels.length).map(({ psi, temperature }, i) => ({
    key: 'tire' + i, label: local(wheels[i], locale), unit: '',
    value: formatNumber(psi, locale, 1) + ' psi · ' + formatNumber(temperature, locale) + ' °C',
  }));
}
