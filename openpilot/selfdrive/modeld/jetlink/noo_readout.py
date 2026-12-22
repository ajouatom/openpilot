"""Springbock NOO v8 lateral prediction from the supplied calibration."""

import json
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def apply_readout(action, corrections, trace):
  """Record exactly the pair applied to this frame, before lane centering."""
  base, steering, actual = corrections
  trace.present = True
  trace.baseBefore = action.desiredCurvature
  trace.parallaxBefore = action.parallaxCurvature
  trace.baseActive = base is not None
  # A NumPy scalar comparison can short-circuit to np.bool_, which pycapnp rejects.
  trace.parallaxActive = bool(steering is not None and actual == 2 and action.parallaxMode in (2, 3))
  if trace.baseActive:
    action.desiredCurvature = base
  if trace.parallaxActive:
    action.parallaxCurvature = steering
  trace.baseAfter = action.desiredCurvature
  trace.parallaxAfter = action.parallaxCurvature


def features(direct, k, v, px):
  return np.stack([direct * v * v, k * v * v, (direct - k) * v * v, (px - direct) * v * v, direct * 30], axis=-1)


@dataclass(frozen=True)
class Prediction:
  curvature: float
  delay: float
  recovery: float
  direct: float
  px: float | None
  active: bool


class Readout:
  def __init__(self, folder):
    weights = json.loads((Path(folder) / "weights7.json").read_text())
    residual = json.loads((Path(folder) / "weights8.json").read_text())["weights"]
    self.residual = {k: np.array(x["coeff"]) for k, x in residual.items()}
    self.px_weight = weights["px_weight"]
    self.temporal = np.array(weights["temporal"])
    self.recovery = np.array(weights["recovery"])
    self.reset()

  def reset(self):
    self.last = None
    self.grace = 0
    self.base = deque(maxlen=6)
    self.history = deque(maxlen=35)
    self.delay = 0.29
    self.peak = 0.0
    self.phase = 0
    self.yaw = 0.0
    self.travel = 0.0
    self.tail = 0.0
    self.mix = 0.0
    self.smooth = 0.11
    self.prev = None
    self.loss = 0.0
    self.extra = 0.0

  def estimate(self, k):
    if len(self.history) < 22:
      return
    pairs = np.array(self.history)
    commands = pairs[:, 0]
    obs = np.r_[pairs[:, 1], k]
    # Fit the time delay to past outputs alone, excluding current output.
    lags = np.arange(0.17, 0.421, 0.005)
    ii = np.arange(max(11, len(commands) - 9), len(commands))
    sampled = np.interp(
      ii[None, :] + 0.5 - (lags[:, None] - 0.08) / 0.05,
      np.arange(len(commands)),
      commands,
    )
    r = np.exp(-0.05 / 0.08)
    residual = obs[ii + 1] - r * obs[ii] - (1 - r) * sampled
    energy = np.ptp(obs[ii + 1])
    if energy > 0.002 and max(obs[ii + 1]) > 0.002:
      best = lags[(residual**2).mean(1).argmin()]
      self.delay += 0.47 * (best - self.delay)

  def select(self, fid, ts, v, k, row, forecast, route):
    if self.last is not None:
      f, t = self.last
      if fid != f + 1 or not 35e6 <= ts - t <= 65e6:
        self.reset()
    self.last = (fid, ts)
    self.smooth = 0.11 + np.interp(np.exp(float(row[1563])), [0.15, 0.25], [0, 0.22])
    raw = float(row[2062]) / max(2.5, v) ** 2
    self.prev = raw if self.prev is None else self.prev + (1 - np.exp(-0.05 / self.smooth)) * (raw - self.prev)
    px = forecast.curvature if forecast is not None else None
    standard = self.prev if px is None else px
    right = route is not None and route[1] == 10
    if route and not right or v <= 2.5 or k < -0.015 or self.travel > 88:
      self.phase = 0
      self.peak = self.yaw = self.travel = self.tail = self.mix = 0.0
    if right and not self.phase and v > 2.5 and k >= -0.015:
      self.phase = 1
    # A turn can be under way before the distance cue expires.
    if right:
      self.grace = 0
    else:
      self.grace += 1
    continuing = self.peak >= 0.028 or (self.grace <= 24 and self.peak >= 0.014 and k >= 0.010 and self.yaw >= 0.028)
    if self.phase and not right and not continuing:
      self.phase = 0
      self.peak = self.yaw = self.travel = 0.0
    request = standard
    self.extra = 0.0
    if self.phase:
      self.estimate(k)
      self.peak = max(self.peak, k)
      self.yaw += max(k, 0) * v * 0.05
      if self.peak > 0.028:
        self.travel += v * 0.05
      if self.phase == 1 and self.peak > 0.035 and self.yaw > 0.75 and k < self.peak * 0.68:
        self.phase = 2
      self.mix = min(1.0, self.mix + 0.08)
      if self.travel > 76:
        self.mix = min(self.mix, max(0, (88 - self.travel) / 12))
      base = self.prev if px is None else self.prev + self.px_weight * (px - self.prev)
      # Only after a right turn has physically started. No reuse of a
      # cancelled route, map or turn instruction. Fade with observed yaw.
      if not right and self.peak >= 0.014 and self.yaw >= 0.028:
        self.loss = min(1.0, self.loss + 0.125)
      else:
        self.loss *= 0.81
      if self.loss > 0.001 and self.phase == 1 and self.prev > 0.0:
        gate = np.clip((0.99 - self.yaw) / 0.37, 0.0, 1.0)
        gate *= np.clip((k - 0.010) / 0.010, 0.0, 1.0)
        x = features(self.prev, k, v, self.prev if px is None else px)
        weight = self.residual["off" if px is None else "on"]
        delta = np.clip(x @ weight, 0.0, min(0.25, 0.12 * self.prev * v * v))
        self.extra = float(delta * self.loss * gate / v**2)
        base += self.extra
      self.base.append(base)
      timed = base
      if len(self.base) == 6 and max(self.base) > 0.0005:
        slope = np.array([(base - self.base[-1 - j]) / (j * 0.05) for j in (1, 3, 5)])
        change = (self.delay - 0.29) * float(self.temporal @ slope)
        # A falling request with the lane still curving right is not a
        # straight-line recovery. Do not advance the unwind in this phase.
        if self.peak > 0.035 and self.yaw > 0.75 and k > 0.012 and slope[1] < 0:
          change = max(0.0, change)
        timed += np.clip(change, -0.40 / v**2, 0.40 / v**2)
      if self.phase == 2:
        left, right_line = float(row[66]), float(row[132])
        width = right_line - left
        e = 0.5 * (left + right_line)
        ahead = 0.5 * float(row[82] + row[148])
        heading = (ahead - e) / 12
        ok = 2.35 <= width <= 4.5 and abs(e) < 1.7 and abs(heading) < 0.18 and max(row[531], row[533]) > -2.2
        target = np.clip((0.047 - k) / 0.032, 0.0, 1.0) if ok else 0.0
        self.tail += np.clip(target - self.tail, -0.12, 0.055)
        inputs = [
          e,
          heading * v,
          k * v * v,
          self.delay * heading * v,
          self.delay * k * v * v,
        ]
        candidate = float(self.recovery @ inputs) / v**2
        delta = np.clip(candidate - timed, -1.05 / v**2, 1.05 / v**2)
        # Keep the steering for the bend until it has nearly straightened.
        if delta < 0 and ahead > 0.25:
          delta *= np.clip((0.020 - k) / 0.010, 0.0, 1.0)
        # Favor a positive forward lane offset at the end of a right turn.
        preview = np.clip((ahead - 0.40) / 0.7, 0.0, 1.0) if ok else 0.0
        lift = np.clip((k - 0.004) / 0.012, 0.0, 1.0)
        timed += self.tail * (0.90 * delta + 0.17 * preview * lift / v**2)
      request = standard + self.mix * (timed - standard)
    else:
      self.loss = 0.0
      self.base.clear()
      self.delay = 0.29
    self.history.append([request, k])
    return Prediction(
      float(request),
      float(self.delay),
      float(self.tail),
      float(self.prev),
      px,
      bool(self.phase),
    )
