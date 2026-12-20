"""Display the driver's predicted horn use. No alert or vehicle output."""
import math
import time


def horn_text(t, probs):
  if not probs or len(t) != len(probs):
    return None
  parts, high = [], 0.
  for horizon, label in ((0., 'now'), (2., '2s'), (4., '4s')):
    for h, p in zip(t, probs, strict=True):
      if abs(h - horizon) < .001 and math.isfinite(p) and 0. <= p <= 1.:
        parts.append(f'{label} {100 * p:.1f}%' if p < .1 else f'{label} {round(100 * p)}%')
        high = max(high, p)
        break
  return ('horn ' + ' · '.join(parts), high) if parts else None


def current_horn(state, now):
  if not state.parallax_horn or not state.started:
    return None
  sm = state.sm
  if (not sm.valid['modelV2'] or not sm.alive['modelV2'] or sm.recv_frame['modelV2'] <= state.started_frame
      or not 0 <= now - sm.recv_time['modelV2'] < .15):
    return None
  model = sm['modelV2']
  if not model.parallaxHead or not model.action.parallaxMode:
    return None
  requests = model.modelRequests
  return horn_text(requests.t, requests.hornProbs)


def draw_horn(state, rect):
  prediction = current_horn(state, time.monotonic())
  if prediction is None:
    return
  import pyray as rl
  from openpilot.system.ui.lib.application import FontWeight, gui_app
  from openpilot.system.ui.lib.text_measure import measure_text_cached

  text, high = prediction
  font = gui_app.font(FontWeight.MEDIUM)
  size = min(30, int(rect.width / 42))
  if size < 16:
    return
  width = measure_text_cached(font, text, size).x
  if width + 20 > rect.width:
    return
  x, y = rect.x + (rect.width - width) / 2, rect.y + 10
  rl.draw_rectangle_rounded(rl.Rectangle(x - 10, y - 5, width + 20, size + 10), .5, 8, rl.Color(0, 0, 0, 110))
  rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, rl.Color(255, 255, 255, 242 if high >= .05 else 166))
