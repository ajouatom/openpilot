"""Springbock NOO v8 lateral channels and curb adjustment."""
import numpy as np

LATERAL = np.array(
  [917 + 15 * i + j for j in (1, 4, 7, 11, 14) for i in range(33)] + [2062],
  dtype=np.int64,
)


def merge(native, values):
  row = native.copy()
  row[LATERAL] = values.reshape(166)
  return row


TIMES = 10 * (np.arange(33) / 32.0) ** 2


def curb_adjust(row, command, net, history=None):
  if net is None or command[10] != 1 or np.count_nonzero(command[:-1]) != 1 or not 0 <= command[-1] <= 1:
    if history is not None:
      history.fill(0)
    return row
  dy = net.run(None, {"plan_row": row[None, :1412].copy(), "navigation": command[None, :]})[0][0]
  if not np.isfinite(dy).all() or dy.max() > 1e-6 or dy.min() < -0.24001:
    raise ValueError("Unexpected curvature model result")
  if history is not None:
    # At 20 Hz, limit a normal change in correction amplitude. Clear immediately
    # on loss of validity or when the current left side has insufficient room.
    if not dy.any():
      history.fill(0)
      return row
    left = max(row[66], row[74], row[536], row[544])
    room = max(0.0, -float(left) - 1.20 + min(float(row[1098]), 0.0))
    wanted = -float(dy.min())
    amount = min(room, np.clip(wanted, float(history[0]) - 0.025, float(history[0]) + 0.025))
    dy = dy * np.float32(float(amount) / max(wanted, 1e-7))
    history[0] = amount
  if not dy.any():
    return row
  result = row.copy()
  plan = result[917:1412].reshape(33, 15)
  dxdt = np.gradient(plan[:, 0].astype(float), TIMES)
  dydt = np.gradient(plan[:, 1].astype(float), TIMES)
  slope = np.gradient(dy.astype(float), TIMES)
  # Change the relative heading with the path tangent. Preserve the baseline heading residual.
  yaw = np.arctan2(dxdt * slope, np.maximum(1.0, dxdt**2 + dydt * (dydt + slope)))
  yaw[0] = 0.0
  rate = np.gradient(yaw, TIMES)
  rate[0] = 0.0
  plan[:, 1] += dy
  plan[:, 11] += yaw
  plan[:, 14] += rate
  return result


def direct_adjust(row, speed, amplitude, candidate, previous):
  base = float(row[2062])
  if not (np.isfinite(speed) and speed > 2.5 and amplitude > 0 and base > 0):
    return 0.0
  left = max(row[66], row[74], row[536], row[544])
  room = -float(left) - 1.20 + min(float(row[1098]), 0.0)
  gain = max(0.0, min(1.0, float(amplitude) / 0.20, room / 0.20))
  cap = min(0.16, 0.18 * base, 0.0025 * speed**2)
  amount = min(previous + 0.02, gain * min(cap, max(0.0, base - candidate)))
  row[2062] = base - amount
  return amount
