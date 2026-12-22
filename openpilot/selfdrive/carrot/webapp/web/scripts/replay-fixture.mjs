/* Synthetic 4 s log at 10 Hz. Regenerate with pycapnp from the repository root.
from openpilot.cereal import log
import base64, bz2
raw = bytearray()
def emit(**service):
  raw.extend(log.Event.new_message(logMonoTime=t, valid=True, **service).to_bytes())
for i in range(40):
  t, sec = 20_000_000_000 + i * 100_000_000, i // 10
  speed, rel = (10 if sec == 0 else 15), (-2 if i < 20 else 2)
  if i % 10 == 0:
    emit(qRoadEncodeIdx=dict(frameId=111+sec, segmentId=sec, timestampSof=t-40_000_000, timestampEof=t))
  emit(carState=dict(canValid=True, gearShifter='drive', speedLimit=60, vCruiseCluster=70, vEgo=speed,
                     steeringAngleDeg=(1,-4,5,0)[sec], aEgo=4 if 10 <= i < 15 else 0))
  emit(radarState=dict(leadOne=dict(status=True, dRel=8+abs(i-20)/5, vRel=rel, vLead=speed+rel)))
  emit(selfdriveState=dict(state='enabled', enabled=True, active=True, personality='standard'))
print(base64.b64encode(bz2.compress(raw)).decode())
*/
export const replayBzip2 = Buffer.from(
  'QlpoOTFBWSZTWQHFwMoAAAB///+/z7fvP+/m+idE1GW9+knOXlSxcnk2JONuaMtqaJLs0APY8oPV71uL1rQVKGjRkME0wTQ0aaaa' +
  'NMAA0jagYQMRk0xGmmARiBo0aGBGjAAgqkGeVM3lUzEz1U0AAAGQBpoAAAAAMgAADQGgA0AAA0eqVR+qZDJ+oQDIwBMjRkGmRiaM' +
  'ExGRgEZAAA0xDQwRpkYJhMmBFREpoBoB5QAAAAGgyAB6gADQeoAyNPU9QGQMgBpp6mjQen6qCJUinpNM9SGmgGgAAAAAAAAaBoAG' +
  'gMgAGjQDQAaGgm4lEukkmWMmVOkykUkymqOMAAAAI4QgAAAAAAABCEIAAAAAAAAQhCAAAAAAAEIQgAAAAAAAVwJXCUitAJKcDVS3' +
  'ASzATZhjAEwuqATg8K2tC0MGAlthAEr8Jh0ioWoCa6pISEswAQCACJMopdJMnXASTJ0zMzJqdJMnAGlpkkjJJIySSMkkjJCUIJQr' +
  'Qg0AJjxIgrUKhQglqVRWFRqySSSQkkkkJGSRkYSqAitLAACDEBIMUGBERIhEGMEgMSLAEgwQIMASISIMiDAEjXgqxASiAkBWICUA' +
  'EioqulASDWASKCAYusAlAIJbtYVq5IBKBKAKtAUCMAEngAC2hABKjAEwKv3rWPDk+YPL8QYHv3QA6xh4VJmg4HSaCIiJ4RAMgOCA' +
  'QDMAEaExjBAMgAAIBII+s51wgbV3FYLm73s4xHUE5y5fQH3ui5SMVKEhw0XlFcjFIEyFsqSaaqxN1lyaoiGxQzRRI6gKCSrUm6ZL' +
  'KkuuTIxmDAzE2u5pFKrBVW8LdigmWASCqX5Vb5mFVui8bl1BVQSkj70uWkvX80lmAlc3SQQaS/ASxL5yDZFYbEiXLYFAgn+Y4hNl' +
  'AJAJFkAsTrNiPfAgVQErNgRB6jtrhsikuGs1BICUwSKfESzuBKgrc+LnT0cVbVru2o9+taVufdXPh8UUhvZKTjlN5I77fyUnHKSs' +
  't45WW+8b/J0OOhx0OJxxOO8YxhCMSMY3oCUgEs3dObcowbxIMntiXdhnb1gXn8ShL9vWh/ToANEBUAToMb5jdwALsBIFwwf6/pi4' +
  'LhsQEzglJICRcF2lIEmfw1Mw32o3zAdwYBgGAYdJ3Z3bHbRbdss1uw0uBM5cDuuQEps7lfmmAzDUesxa6YlrteTQcJ9LhNkCUxKD' +
  'Jw2KaZgyZAcuiBO4xsnXMmdv2T1WZ3ckt3fpO3zqpNhnbDJiol0+tkzP/F3JFOFCQAcXAyg=',
  'base64',
);
