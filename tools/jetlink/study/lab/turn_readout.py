"""Read-only Jetson cluster footer. Hide expired estimates."""
import json
import time
from pathlib import Path


def speed_label(path=Path('/dev/shm/owner-turnlab-v1.json')):
  try:
    with path.open('rb') as f:
      stamp, eta, v1, v2, saved, turning = json.loads(f.read(192))
    age = time.monotonic()-stamp
    if not (0 <= age < .45 and 0 <= eta <= 2 and 0 <= v1 < 100 and 0 <= v2 < 100):
      return ''
    hint = 'TURN' if turning else (f'{max(0., eta-age):.1f}s' if eta else '--')
    return f'SHADOW  {hint}   1s {v1:.0f}   2s {v2:.0f} km/h' + ('   REC' if saved else '')
  except (OSError, ValueError, TypeError):
    return ''


def label(path=Path('/dev/shm/owner-turnlab-v1.json'), wheel=Path('/dev/shm/owner-wheel50.json')):
  speed = speed_label(path)
  try:
    with wheel.open('rb') as f:
      item = json.loads(f.read(480))
    if not (0 <= time.monotonic()-item['stamp'] < .35 and abs(item['skew_ms']) <= 35 and
            0 < item['frame']-item['origin'] < 12 and abs(item['actual']) <= 720 and abs(item['predicted']) <= 720):
      return speed
    tag = ' GAS' if item['gas'] else ''
    degrees = chr(176)
    if 'views' in item:
      fixed, adaptive, weight, phase = item['views']
      if not (abs(fixed) <= 720 and abs(adaptive) <= 720 and 50 <= weight <= 75):
        return speed
      stage = {'straight': '-', 'entry': 'IN', 'hold': 'HOLD', 'return': 'OUT'}[phase]
      return (f"SHADOW W{tag}  ACT {item['actual']:+.0f}{degrees}  50 {fixed:+.0f}{degrees}  "
              f"VAR {adaptive:+.0f}{degrees}  {stage} {weight}%")
    text = f"SHADOW{tag}   ACT {item['actual']:+.0f}{degrees}   SIM50 {item['predicted']:+.0f}{degrees}"
    return text + ('   |   ' + speed.removeprefix('SHADOW  ') if speed else '')
  except (KeyError, OSError, TypeError, ValueError, OverflowError):
    return speed
