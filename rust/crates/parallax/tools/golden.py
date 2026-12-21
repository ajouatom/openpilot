#!/usr/bin/env python3
"""Runs carrot-wip's own Python on made-up drives and writes what it answered, for tests/golden.rs.

usage: golden.py PYTHONPATH_WITH_OPENPILOT NOO_SOURCES OUT [FRAMES]
NOO_SOURCES: noo_math.py, noo_readout.py and weights7/8.json of carrot-wip, noo_ref.py (the plans' kernels in
NumPy) and the two constants files' directory in $NOO_CONSTANTS.
The inputs are formulas both sides can write (see `drive` and `noo_drive` here and in tests/golden.rs).
"""
import json, os, sys
from pathlib import Path
import numpy as np

sys.path[:0] = sys.argv[1:3]
from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
from openpilot.selfdrive.modeld.parallax.vision.side import SideStrips
import noo_math, noo_ref
from noo_readout import Readout

FRAMES = int(sys.argv[4]) if len(sys.argv) > 4 else 700
KEEP = [30, 31, 77, 140, 141, 205, 252, 253, 260, 333, 480, 481, 699] if FRAMES == 700 else list(range(30, FRAMES, 97))
i16, i3 = np.arange(16384), np.arange(3072)

def drive(f):
    speed = max(0., 9. + 9. * np.sin(f / 60.)) if f % 1000 < 600 else 0.
    curvature = 0.02 * np.sin(f / 45.)
    left, right = f // 40 % 5 == 1, f // 55 % 4 == 2
    grid = 1.5 * np.sin(0.37 * i16 + 0.05 * f) * np.cos(0.0013 * i16 * (1 + f % 7))
    early = np.sin(0.21 * i3 + 0.09 * f)
    i = np.arange(12800)
    strips = (i * 7 + i // 80 * 5 + f * 13 + (i * i // 97) % 31) % 256
    return speed, curvature, left, right, grid.astype(np.float32), early.astype(np.float32), strips.astype(np.uint8).reshape(2, 80, 80)

def parallax():
    runner = ParallaxRunner(V4Context(max_bridge=1), V4Head()); out = []
    for f in range(FRAMES):
        if f == 250: continue  # one skipped camera frame
        speed, curvature, left, right, grid, early, strips = drive(f)
        if not 400 <= f < 440: runner.prepare_side(f, strips)
        runner.set_blindspot(f // 70 % 3 == 1, f // 90 % 3 == 2)
        runner.context.rhd = f >= 480
        r = runner.begin(f, f * 50_000_000, speed, curvature, left, right)
        if f in KEEP:
            out.append(dict(frame=f, source=r.source_frame, values=r.prediction.tolist(), acceleration=r.acceleration, curvature=r.curvature,
                            stop=r.should_stop, plan=r.plan.ravel().tolist(), blinkers=r.blinker.ravel().tolist()))
        if f == 300: runner.finish_missing()
        else: runner.context.finish(np.zeros(4), np.zeros((2, 5)), grid, early, None)
    return out

def strips():
    side = SideStrips(np.array([[425.25, 0., 672.], [0., 425.25, 380.], [0., 0., 1.]])); side.calibrate([0.01, 0.03, -0.02])
    y, x = np.mgrid[:760, :1344]
    luma = ((x * 3 + y * 5 + (x * y) // 211) % 256).astype(np.uint8)
    out = side.extract(luma).ravel()
    return dict(every=97, pixels=out[::97].tolist(), total=int(out.astype(np.int64).sum()))

def noo_drive(f):
    """A right turn (frames 0-259), then a left one."""
    row, t = np.zeros(2066, np.float32), noo_ref.T
    right, g = f < 260, f % 260
    v = 11. - 6. * np.sin(np.pi * min(g, 200) / 200.)
    k = (0.06 if right else -0.05) * np.exp(-((g - 110) / 35.) ** 2)
    s = row[917:1412].reshape(33, 15)
    s[:, 0], s[:, 1], s[:, 3], s[:, 11] = v * t, 0.5 * k * v * v * t * t * 0.6, v, k * v * t * 0.6
    row[[608, 610, 612]] = 1.5 + 0.3 * np.sin(g / 50.); row[616], row[604] = 2.4, 2.2
    row[[66, 74, 536, 544]] = -1.7 + 0.2 * np.sin(g / 30.) - (0.6 if g < 130 else 0.); row[132], row[82], row[148] = 1.9, -1.4, 2.0
    row[531], row[533], row[1563] = 1., 1., -1.7 + 0.3 * np.sin(g / 20.)
    row[2062] = k * v * v * 0.8 + 0.05
    turn = s.astype(np.float32).copy(); turn[:, 1] *= 1.3; turn[:, 11] *= 1.2; turn[:, 3] += 0.3
    action = np.float32(k * v * v * 0.9 + 0.06)
    nav = np.zeros(47, np.float32); distance = (90 - g * 0.9) / 100.
    if 0 <= distance <= 1: nav[10 if right else 15], nav[46] = 1, distance
    parallax = 0.9 * k + 0.001 if f % 260 > 60 else None
    return row, turn.ravel(), action, np.float32(row[2062] * 0.7), nav, v, k, parallax

def noo():
    c = Path(os.environ['NOO_CONSTANTS']); shape = np.load(c / 'turn_consts.npz')['noo|c85'].astype(float); z = np.load(c / 'curb_consts.npz')
    w1, b1, w2, cs = (z[n].astype(float) for n in ('w1', 'b1', 'w2', 'shape'))
    class Net:
        def run(self, _, feed): return [noo_ref.curb(feed['plan_row'][0], feed['navigation'][0], w1, b1, w2, 0.01955598779022693634, cs).astype(np.float32)[None]]
    history, steer, last, out = np.zeros(1, np.float32), 0., None, []
    alone, both = Readout(sys.argv[2]), Readout(sys.argv[2])
    for f in range(520):
        row, turn, action, candidate, nav, v, k, px = noo_drive(f)
        active = (7, int(np.argmax(nav[:46]))) if nav[:46].any() else None
        merged = noo_math.merge(row, noo_ref.lateral(row, turn, [action], nav, 255, shape).astype(np.float32))
        if last != active: steer = 0.; history.fill(0)
        last = active
        merged = noo_math.curb_adjust(merged, nav, Net() if active else None, history)
        steer = noo_math.direct_adjust(merged, v, history[0], float(candidate), steer)
        a = alone.select(f, f * 50_000_000, v, k, merged, None, active)
        b = both.select(f, f * 50_000_000, v, k, merged, None if px is None else type('F', (), dict(curvature=px)), active)
        if f % 13 == 0:
            p = merged[917:1412].reshape(33, 15)
            out.append(dict(frame=f, action=float(merged[2062]), amplitude=float(history[0]), y=p[::4, 1].tolist(), heading=p[::4, 11].tolist(), rate=p[::4, 14].tolist(),
                            alone=a.curvature if a.active else None, both=b.curvature if b.active else None))
    return out

result = dict(parallax=parallax(), strips=strips(), noo=noo())
Path(sys.argv[3]).write_text(json.dumps(result))
print(len(result['parallax']), 'forecasts;', sum(r['alone'] is not None for r in result['noo']), 'of', len(result['noo']), 'NOO frames steer; largest wide shift', max(r['amplitude'] for r in result['noo']))
