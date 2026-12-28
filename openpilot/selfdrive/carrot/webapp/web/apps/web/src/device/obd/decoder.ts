import type { ObdReply } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { formatNumber, liveMetrics, local, tireMetrics, type Words } from './numbers.ts';

// obdd already removed the service and identifier echo. All offsets start at the payload.
function payload(hex: string) {
  if (!hex || hex.length % 2 || /[^0-9a-f]/i.test(hex)) return;
  const bytes = new Uint8Array(hex.length / 2);
  for (let i = 0; i < bytes.length; i++) bytes[i] = parseInt(hex.slice(2 * i, 2 * i + 2), 16);
  return new DataView(bytes.buffer);
}

const byte = (n: number) => n.toString(16).toUpperCase().padStart(2, '0');
const raw = (hex: string) => hex.toUpperCase() || '—';

export function supportedPids(command: string, hex: string): string[] {
  const data = payload(hex);
  if (!/^01[02468ace]0$/i.test(command) || !data) return [];
  const base = parseInt(command.slice(2), 16);
  const ids: string[] = [];
  for (let i = 0; i < Math.min(32, data.byteLength * 8) && base + i < 255; i++) {
    if (data.getUint8(i >> 3) & (0x80 >> (i % 8))) ids.push(byte(base + i + 1));
  }
  return ids;
}

type Formula = 'u8' | 'u16' | 'percent' | 'temp' | 'rpm' | 'volts' | 'load' | 'torque' | 'odometer';
const pids: Record<string, [Words, string, Formula]> = {
  '04': [['계산 부하', 'Calculated load', '计算负荷'], '%', 'percent'],
  '05': [['냉각수 온도', 'Coolant temperature', '冷却液温度'], '°C', 'temp'],
  '0C': [['엔진 회전수', 'Engine speed', '发动机转速'], 'rpm', 'rpm'],
  '0D': [['차속', 'Vehicle speed', '车速'], 'km/h', 'u8'],
  '0F': [['흡기 온도', 'Intake air temperature', '进气温度'], '°C', 'temp'],
  '11': [['스로틀 위치', 'Throttle position', '节气门位置'], '%', 'percent'],
  '1C': [['OBD 규격', 'OBD standard', 'OBD 标准'], '', 'u8'],
  '1F': [['시동 후 시간', 'Engine run time', '启动后运行时间'], 's', 'u16'],
  '21': [['경고등 켜진 뒤 주행거리', 'Distance with warning light on', '故障灯亮起后行驶距离'], 'km', 'u16'],
  '2F': [['연료 잔량', 'Fuel level', '剩余燃油'], '%', 'percent'],
  '30': [['코드 삭제 후 워밍업 횟수', 'Warm-ups since codes cleared', '清除故障码后的暖机次数'], '', 'u8'],
  '31': [['코드 삭제 후 주행거리', 'Distance since codes cleared', '清除故障码后的行驶距离'], 'km', 'u16'],
  '33': [['대기압', 'Barometric pressure', '大气压力'], 'kPa', 'u8'],
  '42': [['제어 모듈 전압', 'Control module voltage', '控制模块电压'], 'V', 'volts'],
  '43': [['절대 부하', 'Absolute load', '绝对负荷'], '%', 'load'],
  '45': [['상대 스로틀 위치', 'Relative throttle position', '相对节气门位置'], '%', 'percent'],
  '46': [['외기 온도', 'Ambient temperature', '环境温度'], '°C', 'temp'],
  '49': [['가속 페달 위치 D', 'Accelerator position D', '加速踏板位置 D'], '%', 'percent'],
  '4A': [['가속 페달 위치 E', 'Accelerator position E', '加速踏板位置 E'], '%', 'percent'],
  '4D': [['경고등 점등 시간', 'Time with warning light on', '故障灯亮起时间'], 'min', 'u16'],
  '4E': [['코드 삭제 후 시간', 'Time since codes cleared', '清除故障码后的时间'], 'min', 'u16'],
  '51': [['연료 종류', 'Fuel type', '燃料类型'], '', 'u8'],
  '5A': [['상대 가속 페달 위치', 'Relative accelerator position', '相对加速踏板位置'], '%', 'percent'],
  '5B': [['하이브리드 배터리 잔량', 'Hybrid battery charge', '混合动力电池电量'], '%', 'percent'],
  '61': [['운전자 요구 토크', 'Requested torque', '请求扭矩'], '%', 'torque'],
  '62': [['실제 토크', 'Actual torque', '实际扭矩'], '%', 'torque'],
  '63': [['기준 토크', 'Reference torque', '参考扭矩'], 'N·m', 'u16'],
  'A6': [['총 주행거리', 'Odometer', '总里程'], 'km', 'odometer'],
};

export function pidLabel(pid: string, locale: Locale) {
  const spec = pids[pid.toUpperCase()];
  return spec ? local(spec[0], locale) : pid;
}

function pidValue(pid: string, data: DataView, locale: Locale) {
  const spec = pids[pid];
  if (!spec) return;
  const [, unit, formula] = spec;
  const a = data.getUint8(0);
  const u16 = data.byteLength >= 2 ? data.getUint16(0) : NaN;
  const format = (n: number, digits = 0) => Number.isFinite(n)
    ? (formatNumber(n, locale, digits) + ' ' + unit).trimEnd() : undefined;
  switch (formula) {
    case 'u8': return format(a);
    case 'u16': return format(u16);
    case 'percent': return format(a * 100 / 255, 1);
    case 'temp': return format(a - 40);
    case 'rpm': return format(u16 / 4, u16 % 4 === 0 ? 0 : u16 % 2 === 0 ? 1 : 2);
    case 'volts': return format(u16 / 1000, 2);
    case 'load': return format(u16 * 100 / 255, 1);
    case 'torque': return format(a - 125);
    case 'odometer': return data.byteLength >= 4 ? format(data.getUint32(0) / 10, 1) : undefined;
  }
}

const flags: Words[] = [
  ['지금 고장', 'Failed now', '当前故障'],
  ['이번 운행 중 고장', 'Failed this cycle', '本次行驶中发生故障'],
  ['대기(미확정)', 'Pending', '待确认'],
  ['확정', 'Confirmed', '已确认'],
  ['삭제 후 검사 전', 'Not tested since cleared', '清除后未检测'],
  ['삭제 후 고장 발생', 'Failed since cleared', '清除后发生过故障'],
  ['이번 운행 중 검사 전', 'Not tested this cycle', '本次行驶中未检测'],
  ['경고등 요청', 'Warning light requested', '请求点亮故障灯'],
];

function faults(data: DataView) {
  // 59 02 has one availability mask, then four bytes per DTC. A fragment is not a clean report.
  if ((data.byteLength - 1) % 4) return;
  const found: { code: string; status: number }[] = [];
  for (let i = 1; i < data.byteLength; i += 4) {
    const bits = data.getUint16(i);
    const subtype = data.getUint8(i + 2);
    if (!bits && !subtype) continue;
    const code = 'PCBU'[bits >> 14] + (bits & 0x3fff).toString(16).padStart(4, '0').toUpperCase();
    found.push({ code: code + '-' + byte(subtype), status: data.getUint8(i + 3) });
  }
  return found;
}

export const faultCodes = (hex: string) => {
  const data = payload(hex);
  return (data && faults(data) || []).map(fault => fault.code);
};

function dtcs(data: DataView, locale: Locale) {
  const found = faults(data);
  if (!found) return;
  return found.map(({ code, status }) => {
    const active = flags.filter((_, index) => status & (1 << index)).map(label => local(label, locale));
    return [code, byte(status), ...active].join(' · ');
  }).join('\n') || local(['고장코드 없음', 'No trouble codes', '无故障码'], locale);
}

const identifiers: Record<string, Words> = {
  F180: ['부트 SW 식별', 'Boot software ID', '引导软件标识'],
  F181: ['앱 SW 식별', 'Application software ID', '应用软件标识'],
  F182: ['앱 데이터 식별', 'Application data ID', '应用数据标识'],
  F186: ['현재 진단 세션', 'Current diagnostic session', '当前诊断会话'],
  F187: ['부품번호', 'Part number', '零件号'],
  F188: ['ECU SW 번호', 'ECU software number', 'ECU 软件编号'],
  F189: ['ECU SW 버전', 'ECU software version', 'ECU 软件版本'],
  F18A: ['공급사', 'Supplier', '供应商'],
  F18B: ['제조일', 'Manufacture date', '生产日期'],
  F18C: ['시리얼 번호', 'Serial number', '序列号'],
  F190: ['차대번호', 'VIN', '车辆识别码'],
  F191: ['ECU HW 번호', 'ECU hardware number', 'ECU 硬件编号'],
  F192: ['공급사 HW 번호', 'Supplier hardware number', '供应商硬件编号'],
  F193: ['공급사 HW 버전', 'Supplier hardware version', '供应商硬件版本'],
  F194: ['공급사 SW 번호', 'Supplier software number', '供应商软件编号'],
  F195: ['공급사 SW 버전', 'Supplier software version', '供应商软件版本'],
  F197: ['시스템 이름', 'System name', '系统名称'],
  F199: ['프로그래밍 날짜', 'Programming date', '编程日期'],
  F19D: ['장착 날짜', 'Installation date', '安装日期'],
  F19E: ['ODX 파일', 'ODX file', 'ODX 文件'],
};

export function didLabel(did: string, locale: Locale) {
  const name = identifiers[did.toUpperCase()];
  return name ? local(name, locale) : did;
}

const sessions: Words[] = [
  ['기본', 'Default', '默认'], ['프로그래밍', 'Programming', '编程'],
  ['확장', 'Extended', '扩展'], ['안전 시스템', 'Safety system', '安全系统'],
];

function identify(did: string, data: DataView, hex: string, locale: Locale) {
  if (did === 'F186') {
    const session = sessions[data.getUint8(0) - 1];
    return session ? local(session, locale) : hex.slice(0, 2);
  }
  if (['F18B', 'F199', 'F19D'].includes(did) && /^(?:\d{2})?\d{6}$/.test(hex)) {
    const date = hex.length === 6 ? '20' + hex : hex;
    return [date.slice(0, 4), date.slice(4, 6), date.slice(6)].join('-');
  }
  const text = new TextDecoder('ascii').decode(data).replace(/^[\x00\xff ]+|[\x00\xff ]+$/g, '');
  if (did === 'F190' && (!/^[A-HJ-NPR-Z0-9]{17}$/.test(text) || new Set(text).size === 1)) {
    return local(['유효한 17자리 VIN 아님', 'Invalid 17-character VIN', '无效的 17 位车辆识别码'], locale);
  }
  return /^[ -~]+$/.test(text) ? text : hex;
}

function watched(ecu: string, did: string, b: DataView, locale: Locale) {
  const u8 = (offset: number) => b.getUint8(offset);
  const u16 = (offset: number) => b.getUint16(offset);
  const fields = (values: Record<string, number>) => liveMetrics({ profile: '', values }, locale)
    .map(m => m.label + ' ' + m.value + ' ' + m.unit).join(' · ');
  const temps = (start: number, offsets: number[]) => offsets
    .map((offset, i) => 'B' + String(start + i).padStart(2, '0') + ' ' + b.getInt8(offset) + ' °C').join(' · ');

  // E-GMP identifiers overlap between ECUs. Decode only a matching address with a complete payload.
  if (ecu === '7E4') {
    if (did === '0101' && b.byteLength >= 59) {
      const packCurrent = b.getInt16(10) / 10;
      const packVoltage = u16(12) / 10;
      return fields({
        socBms: u8(4) / 2, requestedChargeCurrent: u16(7) / 10, packCurrent, packVoltage,
        packPower: packCurrent * packVoltage / 1000, battTempMax: b.getInt8(14), battTempMin: b.getInt8(15),
        cellVoltageMax: u8(23) / 50, cellVoltageMaxNo: u8(24), cellVoltageMin: u8(25) / 50, cellVoltageMinNo: u8(26),
        auxBatteryVoltage: u8(29) / 10, cumChargeAh: b.getUint32(30) / 10, cumDischargeAh: b.getUint32(34) / 10,
        cumEnergyCharged: b.getUint32(38) / 10, cumEnergyDischarged: b.getUint32(42) / 10,
        operatingHours: b.getUint32(46) / 3600, inverterCapVoltage: u16(51), motorRpmRear: b.getInt16(53),
        motorRpmFront: b.getInt16(55), isolationKohm: u16(57),
      }) + ' · ' + temps(1, [16, 17, 18, 19, 20]);
    }
    if (did === '0105' && b.byteLength >= 43) {
      const summary = fields({
        availChargePower: u16(16) / 100, availDischargePower: u16(18) / 100, battHeaterTemp: b.getInt8(23),
        soh: u16(25) / 10, remainingEnergy: u16(28) / 500, socDisplay: u8(31) / 2,
      });
      return [
        summary,
        u8(27) && local(['최저 열화도 셀', 'Cell with lowest health', '健康度最低的单体'], locale) + ' #' + u8(27),
        u8(30) && local(['최고 열화도 셀', 'Cell with highest health', '健康度最高的单体'], locale) + ' #' + u8(30),
        temps(6, [9, 10, 11, 12, 13, 14, 15, 39, 40, 41, 42]),
      ].filter(Boolean).join(' · ');
    }
    const block = ['0102', '0103', '0104', '010A', '010B', '010C'].indexOf(did);
    if (block >= 0 && b.byteLength >= 36) {
      return Array.from({ length: 32 }, (_, i) =>
        '#' + (block * 32 + i + 1) + ' ' + formatNumber(u8(i + 4) / 50, locale, 2) + ' V').join(' · ');
    }
    if ((did === '0135' || did === '0136') && b.byteLength >= 68) {
      const first = did === '0135' ? 1 : 17;
      return Array.from({ length: 16 }, (_, i) =>
        'M' + String(first + i).padStart(2, '0') + ' ' + formatNumber(u16(6 + i * 4) / 10, locale, 1) + ' %').join(' · ');
    }
  }
  if (ecu === '7E3' && did === 'E001' && b.byteLength >= 26) {
    return fields({ dcLinkVoltage: b.getUint16(6, true) / 50, motorTorque: b.getInt16(18, true) / 10,
      mcuTemp: b.getUint16(24, true) / 100 });
  }
  if (ecu === '7B3' && did === '0100' && b.byteLength >= 7) {
    return fields({ indoorTemp: u8(5) / 2 - 40, outdoorTemp: u8(6) / 2 - 40 });
  }
  if (ecu === '7A0' && did === 'C00B' && b.byteLength >= 21) {
    const tires = Array.from({ length: 4 }, (_, i) => ({ psi: u8(4 + 5 * i) / 5, temperature: u8(5 + 5 * i) - 50 }));
    return tireMetrics({ tires }, locale).map(m => m.label + ' ' + m.value).join(' · ');
  }
  if (ecu === '7E5' && did === 'E011' && b.byteLength >= 21) {
    return local(['보조 배터리 잔량', 'Auxiliary battery charge', '辅助电池电量'], locale) + ' ' + u8(20) + ' %';
  }
}

export function decodeDid(did: string, hex: string, locale: Locale, ecu = ''): string {
  const data = payload(hex);
  const id = did.toUpperCase();
  if (!data) return raw(hex);
  if (identifiers[id]) return identify(id, data, raw(hex), locale);
  return watched(ecu.toUpperCase(), id, data, locale) ?? raw(hex);
}

const negative: Record<string, Words> = {
  '10': ['일반 거부', 'General rejection', '一般拒绝'],
  '11': ['지원하지 않는 서비스', 'Unsupported service', '不支持此服务'],
  '12': ['지원하지 않는 하위 기능', 'Unsupported subfunction', '不支持此子功能'],
  '13': ['요청 길이 또는 형식 오류', 'Invalid request length or format', '请求长度或格式错误'],
  '14': ['응답이 너무 김', 'Response too long', '响应过长'],
  '21': ['처리 중, 나중에 다시 시도', 'Busy, try again later', '正忙，请稍后重试'],
  '22': ['요청 조건 불충족', 'Conditions not met', '条件不满足'],
  '24': ['요청 순서 오류', 'Request sequence error', '请求顺序错误'],
  '31': ['범위 밖 요청', 'Request out of range', '请求超出范围'],
  '33': ['보안 접근 필요', 'Security access required', '需要安全访问权限'],
  '72': ['기록 실패', 'Programming failure', '编程失败'],
  '78': ['응답 대기 중', 'Response pending', '等待响应'],
  '7E': ['현재 세션에서 지원하지 않는 하위 기능', 'Subfunction unavailable in this session', '当前会话不支持此子功能'],
  '7F': ['현재 세션에서 지원하지 않는 서비스', 'Service unavailable in this session', '当前会话不支持此服务'],
  '81': ['회전수 너무 높음', 'Engine speed too high', '转速过高'],
  '83': ['엔진 또는 모터 작동 중', 'Engine or motor running', '发动机或电机运行中'],
  '88': ['차속 너무 높음', 'Vehicle speed too high', '车速过高'],
  '8F': ['브레이크 스위치 미작동', 'Brake switch inactive', '制动开关未启用'],
  '90': ['기어가 P 또는 N이 아님', 'Gear not in park or neutral', '档位不在 P 或 N'],
};

export function errorLabel(error: string, locale: Locale): string {
  if (error === 'no_data') return local(['응답 없음', 'No response', '无响应'], locale);
  if (error === 'disconnected') return local(['연결 안 됨', 'Disconnected', '未连接'], locale);
  const code = /^negative_([a-f0-9]{2})$/i.exec(error)?.[1].toUpperCase();
  if (code) return 'NRC ' + code + ' · ' + local(negative[code] ?? ['요청 거부', 'Request rejected', '请求被拒绝'], locale);
  return local(['알 수 없는 응답', 'Unknown response', '未知响应'], locale);
}

export function decodeReply(command: string, reply: ObdReply, locale: Locale, ecu = ''): string {
  if (!reply.ok) return errorLabel(reply.error, locale);
  const id = command.toUpperCase();
  if (/^22[\dA-F]{4}$/.test(id)) return decodeDid(id.slice(2), reply.hex, locale, ecu);
  const data = payload(reply.hex);
  if (!data) return raw(reply.hex);
  if (/^01[02468ACE]0$/.test(id)) return supportedPids(id, reply.hex).join(', ') || '—';
  if (/^01[\dA-F]{2}$/.test(id)) return pidValue(id.slice(2), data, locale) ?? raw(reply.hex);
  if (id.startsWith('1902')) return dtcs(data, locale) ?? raw(reply.hex);
  return raw(reply.hex);
}
