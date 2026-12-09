"""Carrot Web OBD diagnostic tool: request policy and pure decoders shared by obdd and the web server.

Ported from the owner's project/obd diag.py (ECU map, NRC, DTC decode, status bits, ident DIDs, Mode 01 formulas) and
docs/ioniq5_diag_map.md (DIDs each ECU answered on the car). The web may only send what check() allows:
0x22 one-DID reads, 0x19 ReadDTCInformation, OBD Mode 01 reads, and 0x14 FF FF FF (clear all DTCs) only while parked.
Never 0x2E/0x2F/0x31/0x11/0x27/0x10. The server and obdd both call check() (defense in depth).
"""
import re

from openpilot.selfdrive.carrot.obd.decode import CELL_DIDS, DECODERS, cells, tires

DIAG_DIR = '/dev/shm/obd_diag'  # obdd <-> Carrot Web file queue (obdd.py docstring)

# Request address -> (name, description); replies come from address + 8. Owner's diag.py ECUS (measured).
ECUS = {
  0x7E0: ('ECM', '엔진 제어 (내연기관·하이브리드)'),  # Mode 01 responder on non-EV Hyundai/Kia (obdd profile ICE)
  0x7E2: ('VCU', '차량 제어'), 0x7E3: ('MCU', '구동 모터 · 인버터'), 0x7E4: ('BMS', '고전압 배터리'),
  0x7E5: ('ICCU', '충전기 · 저전압 변환'), 0x7E6: ('SCU', '전자식 변속'), 0x7A0: ('BDC', '바디 · 타이어 압력'),
  0x7B3: ('HVAC', '에어컨 · 히터'), 0x7C4: ('SVM', '카메라 · 서라운드 뷰'), 0x7C6: ('CLU', '계기반'),
  0x7D0: ('FR_RDR', '전방 레이더'), 0x7D1: ('ESC', 'ABS · 자세 제어'), 0x7D2: ('SRS', '에어백'),
  0x7D4: ('MDPS', '전동 조향'), 0x730: ('ADAS', '주행 보조 제어기'),
}
NO_CLEAR: set[int] = set()  # owner 12-08: airbag (7D2) clear allowed too; same park + double-confirm + backup gate as every ECU
# 0x22 DIDs that answered on the car (ioniq5_diag_map.md §2, §4).
DIDS = {
  0x7E4: (0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0x0106, 0x0107, 0x0108, 0x010A, 0x010B, 0x010C, 0x0111, 0x0114,
          *range(0x0130, 0x0139), 0x01F2),
  0x7D0: (0x0121, 0x0123, 0x0125, 0x0126, 0x0127, 0x0128, 0x0129, 0x0131, 0x0171),
  0x7B3: (0x0100, 0x0101, 0x0102, 0x0103, 0x01A0, 0x01A1, 0x01A2, 0x01A3),
  0x7C6: (0x0100, 0x0101, 0x0102, 0x0103, 0x010A, 0x0110, 0x01A0),
  0x7D1: (0x0100, 0x0104, 0x0105, 0x0106, 0x0109),
  0x7C4: (0x0100, 0x0101, 0x0102, 0x0103),
  0x7D4: (0x0101, 0x0102, 0x0112),
  0x7D2: (0x0149, 0x01D0),
  0x7E6: (0x01A0,),
  0x7E3: (0xE001,),
  0x7E5: (0xE011,),
  0x7A0: (0xC00B,),
}
MODE01_ECU = 0x7E3  # the only Mode 01 responder in the owner's 10-12 read (7EB)
IDENT_DIDS = {
  0xF180: '부트 SW 식별', 0xF181: '앱 SW 식별', 0xF182: '앱 데이터 식별', 0xF186: '현재 진단 세션', 0xF187: '부품번호',
  0xF188: 'ECU SW 번호', 0xF189: 'ECU SW 버전', 0xF18A: '공급사', 0xF18B: '제조일', 0xF18C: '시리얼 번호',
  0xF190: '차대번호', 0xF191: 'ECU HW 번호', 0xF192: '공급사 HW 번호', 0xF193: '공급사 HW 버전',
  0xF194: '공급사 SW 번호', 0xF195: '공급사 SW 버전', 0xF197: '시스템 이름', 0xF199: '프로그래밍 날짜',
  0xF19D: '장착 날짜', 0xF19E: 'ODX 파일',
}
QUICK_DIDS = (0xF187, 0xF189, 0xF18B, 0xF190, 0xF191)
CLEAR = '14FFFFFF'
READS = re.compile(r'22[0-9A-F]{4}|19[0-9A-F]{2}(?:[0-9A-F]{2}){0,5}|01[0-9A-F]{2}')

NRC = {
  0x10: '일반 거부', 0x11: '지원하지 않는 서비스', 0x12: '지원하지 않는 하위 기능', 0x13: '요청 길이/형식 오류',
  0x14: '응답이 너무 김', 0x21: '바쁨 - 다시 시도', 0x22: '지금 조건에서는 안 됨', 0x24: '요청 순서 오류',
  0x31: '범위 밖 요청', 0x33: '보안 접근 필요', 0x72: '기록 실패', 0x78: '처리 중 (응답 대기)',
  0x7E: '이 세션에서 지원 안 함 (하위 기능)', 0x7F: '이 세션에서 지원 안 함', 0x81: '회전수 너무 높음',
  0x83: '엔진/모터 작동 중', 0x88: '차속 너무 높음', 0x8F: '브레이크 스위치 미작동', 0x90: '변속 레버가 P/N 아님',
}
STATUS_BITS = ((0x01, '지금 고장'), (0x02, '이번 운행 중 고장'), (0x04, '대기(미확정)'), (0x08, '확정'),
               (0x10, '지운 뒤 아직 검사 안 함'), (0x20, '지운 뒤 고장 있었음'), (0x40, '이번 운행 중 검사 안 함'),
               (0x80, '경고등 요청'))


def check(ecu, req, parked=False):
  """Raise ValueError unless the web may send req to ecu. parked: carState says P and standstill (clear only)."""
  if not isinstance(ecu, int) or ecu not in ECUS:
    raise ValueError(f'unknown ECU {ecu!r}')
  if not isinstance(req, str):
    raise ValueError('request must be hex text')
  if req == CLEAR:
    if ecu in NO_CLEAR:
      raise ValueError(f'{ECUS[ecu][0]}: 고장코드 지우기 금지')
    if not parked:
      raise ValueError('P단 정차 상태에서만 지울 수 있습니다')
    return
  if not READS.fullmatch(req):
    raise ValueError(f'허용되지 않는 요청 {req[:16]!r}')


def is_parked(car_state):
  return str(car_state.gearShifter).rsplit('.', 1)[-1].lower() == 'park' and bool(car_state.standstill)


def parse(resp, req):
  """ELM327 reply text -> (True, bytes after the positive echo) | (False, error text). Owner's diag.py parse()."""
  s = (resp or '').strip()
  m = re.match(r'^([0-9A-Fa-f]{3})\s', s)
  total = int(m.group(1), 16) if m else None
  body = re.sub(r'(^|\s)[0-9A-F]+:', '', s[(m.end() if m else 0):], flags=re.I)
  hx = ''.join(re.findall(r'[0-9A-Fa-f]{2}', body.replace(' ', ''))).upper()
  sid = int(req[:2], 16)
  pos = '%02X' % (sid + 0x40)
  echo = pos + req[2:6] if sid == 0x22 else pos + req[2:4] if sid in (0x19, 0x01) else pos
  i = hx.find(echo)
  if i >= 0:
    rest = hx[i + len(echo):]
    b = bytes.fromhex(rest[:len(rest) // 2 * 2])
    return True, b[:max(0, total - len(echo) // 2)] if total else b
  if neg := re.search('7F%02X([0-9A-F]{2})' % sid, hx):
    c = int(neg.group(1), 16)
    return False, '거부 %02X: %s' % (c, NRC.get(c, '알 수 없음'))
  if 'NO DATA' in s.upper() or not hx:
    return False, '응답 없음'
  return False, '알 수 없는 응답: ' + s[:60]


def dtc_code(b0, b1):
  return '%s%d%X%X%X' % ('PCBU'[b0 >> 6], (b0 >> 4) & 3, b0 & 0xF, b1 >> 4, b1 & 0xF)


def decode_dtcs(data):
  """59 02 payload: [availability mask] + (DTC 3 bytes + status 1 byte)*."""
  out = []
  recs = data[1:]
  for i in range(0, len(recs) - 3, 4):
    b0, b1, ftb, st = recs[i:i + 4]
    if b0 == b1 == ftb == 0:
      continue
    out.append({'code': dtc_code(b0, b1), 'ftb': '%02X' % ftb, 'raw': '%02X%02X%02X' % (b0, b1, ftb), 'status': '%02X' % st,
                'flags': [t for mask, t in STATUS_BITS if st & mask]})
  return out


def text_or_hex(b):
  t = bytes(b).strip(b'\x00\xff ')
  return t.decode('ascii') if t and all(32 <= c < 127 for c in t) else bytes(b).hex().upper()


def bcd_date(b):
  h = bytes(b).hex()
  if re.fullmatch(r'\d{6}', h):
    return f'20{h[:2]}-{h[2:4]}-{h[4:6]}'
  return f'{h[:4]}-{h[4:6]}-{h[6:8]}' if re.fullmatch(r'\d{8}', h) else None


def fmt_ident(did, b):
  if did == 0xF190:
    v = text_or_hex(b)
    return v if re.fullmatch(r'[A-HJ-NPR-Z0-9]{17}', v) and len(set(v)) > 1 else '유효한 17자리 VIN 아님'
  if did == 0xF186 and b:
    return {1: '기본', 2: '프로그래밍', 3: '확장', 4: '안전 시스템'}.get(b[0], '%02X' % b[0])
  if did in (0xF18B, 0xF199, 0xF19D):
    return bcd_date(b) or text_or_hex(b)
  return text_or_hex(b)


def _u16(b):
  return (b[0] << 8) | b[1]


def _pct(b):
  return round(b[0] * 100 / 255, 1)


MODE01 = {  # PID: (name, unit, formula) — SAE J1979 public definitions, owner's diag.py MODE01
  0x0C: ('엔진 회전수', 'rpm', lambda b: _u16(b) / 4), 0x04: ('계산 부하', '%', _pct), 0x05: ('냉각수 온도', '°C', lambda b: b[0] - 40), 0x0D: ('차속', 'km/h', lambda b: b[0]),
  0x0F: ('흡기 온도', '°C', lambda b: b[0] - 40), 0x11: ('스로틀 위치', '%', _pct),
  0x1C: ('OBD 규격', '', lambda b: b[0]), 0x1F: ('시동 후 시간', 's', _u16),
  0x21: ('경고등 켜진 뒤 주행거리', 'km', _u16), 0x2F: ('연료 잔량', '%', _pct),
  0x30: ('코드 지운 뒤 워밍업 횟수', '', lambda b: b[0]), 0x31: ('코드 지운 뒤 주행거리', 'km', _u16),
  0x33: ('대기압', 'kPa', lambda b: b[0]), 0x42: ('제어 모듈 전압', 'V', lambda b: round(_u16(b) / 1000, 2)),
  0x43: ('절대 부하', '%', lambda b: round(_u16(b) * 100 / 255, 1)), 0x45: ('상대 스로틀 위치', '%', _pct),
  0x46: ('외기 온도', '°C', lambda b: b[0] - 40), 0x49: ('가속 페달 위치 D', '%', _pct),
  0x4A: ('가속 페달 위치 E', '%', _pct), 0x4D: ('경고등 켜진 시간', 'min', _u16), 0x4E: ('코드 지운 뒤 시간', 'min', _u16),
  0x51: ('연료 종류', '', lambda b: b[0]), 0x5A: ('상대 가속 페달 위치', '%', _pct),
  0x5B: ('하이브리드 배터리 잔량', '%', _pct), 0x61: ('운전자 요구 토크', '%', lambda b: b[0] - 125),
  0x62: ('실제 토크', '%', lambda b: b[0] - 125), 0x63: ('기준 토크', 'N·m', _u16),
  0xA6: ('총 주행거리', 'km', lambda b: round(int.from_bytes(bytes(b[:4]), 'big') / 10, 1)),
}


def decode(ecu, req, data):
  """Positive payload -> something the dialog can show directly; None when there is no decoder (raw hex only)."""
  sid = req[:2]
  if sid == '19' and req[2:4] == '02':
    return {'dtcs': decode_dtcs(data)}
  if sid == '01':
    pid = int(req[2:4], 16)
    if pid % 0x20 == 0:  # supported-PID bitmap
      m = int.from_bytes(bytes(data[:4]).ljust(4, b'\0'), 'big')
      return {'supported': [pid + i + 1 for i in range(32) if m & (1 << (31 - i))]}
    if pid in MODE01 and data:
      name, unit, fn = MODE01[pid]
      try:
        return {'name': name, 'unit': unit, 'value': fn(data)}
      except IndexError:
        return None
    return None
  if sid == '22':
    did = int(req[2:6], 16)
    if did in IDENT_DIDS:
      return {'name': IDENT_DIDS[did], 'value': fmt_ident(did, data)}
    if (ecu, did) in DECODERS:
      return DECODERS[ecu, did](bytes(data))
    if ecu == 0x7E4 and did in CELL_DIDS:
      return {'cellVoltages': cells(data)}
    if (ecu, did) == (0x7A0, 0xC00B):
      return {'tires': tires(data)}
    if (ecu, did) == (0x7E5, 0xE011) and len(data) > 20:
      return {'auxBatterySoc': data[20]}  # ioniq5_diag_map.md §4
  return None
