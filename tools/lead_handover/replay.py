"""Read-only comparison on local rlog.zst files. No subscriptions, Params writes or vehicle outputs."""

import argparse
import csv
import sys
from collections import deque
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

from .candidate import Replay, bounded_extra, second


def read_log(path):
  import zstandard
  from openpilot.cereal import log

  with path.open("rb") as source, zstandard.ZstdDecompressor().stream_reader(source) as stream:
    selected = {"carParams", "modelV2", "carControl", "liveTracks", "livePose", "carState", "radarState", "longitudinalPlan"}
    events = (e for e in log.Event.read_multiple_bytes(stream.read()) if e.which() in selected)
    yield from sorted(events, key=lambda e: e.logMonoTime)


def frames(events):
  from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController, _model_path
  from openpilot.selfdrive.carrot.radar_motion.predictor import project_to_model_path
  from openpilot.selfdrive.carrot.radar_motion.primary import vision_lead_from_model
  from openpilot.selfdrive.carrot.radar_motion.timing import front_radar_distance_delay_s

  radar = DPathRadarController(True, 1, production_live_tracks=True)
  recent = {name: deque(maxlen=40) for name in ("carState", "modelV2", "carControl", "liveTracks", "livePose")}
  tracker = Replay()
  snapshots = deque(maxlen=6)
  prev = None
  for e in events:
    k = e.which()
    if k == "carParams":
      radar.front_radar_measurement_delay_s = front_radar_distance_delay_s(e.carParams)
    elif k in recent:
      recent[k].append(e)
    elif k == "radarState":
      if not all(recent.values()):
        continue
      r = e.radarState
      model = next((z for z in reversed(recent["modelV2"]) if z.logMonoTime == r.mdMonoTime), None)
      state = next((z for z in reversed(recent["carState"]) if z.logMonoTime == r.carStateMonoTime), None)
      tracks, pose, control = (recent[name][-1] for name in ("liveTracks", "livePose", "carControl"))
      if model is None or state is None:
        snapshots.clear()
        tracker = Replay()
        continue
      cs, md = state.carState, model.modelV2
      mt = (md.timestampEof or r.mdMonoTime) * 1e-9
      v = cs.vEgo
      skew = mt - tracks.logMonoTime * 1e-9
      path_points = _model_path(md)
      valid = all(z.valid and 0 <= e.logMonoTime - z.logMonoTime < 200_000_000 for z in (e, model, state, tracks, pose, control))
      angular = pose.livePose.angularVelocityDevice
      valid = valid and bool(path_points) and pose.livePose.inputsOK and pose.livePose.sensorsOK and angular.valid
      vision = vision_lead_from_model(md)
      obs = {}
      if valid:
        for point in radar._points_at_model_time(tracks.liveTracks.points, v, skew):
          if point.source == "frontRadar" and point.measured and 1 < point.d_rel < 105 and abs(point.y_rel) < 9:
            dp = project_to_model_path(path_points, point.d_rel, point.y_rel).d_path
            obs[point.track_id] = (point.d_rel, point.y_rel, point.v_lead, dp, point.yv_rel, point.a_lead)
      f = {
        "mt": mt,
        "skew": skew,
        "valid": valid,
        "v": v,
        "ax": cs.aEgo,
        "blink": int(cs.leftBlinker) - int(cs.rightBlinker),
        "steer": cs.steeringAngleDeg,
        "w": -angular.z,
        "active": control.carControl.longActive,
        "gas": cs.gasPressed,
        "brake": cs.brakePressed,
        "vis": (vision.d_rel, vision.y_rel, vision.velocity, vision.probability, vision.v_std) if vision else None,
        "one": r.leadOne.to_dict() if r.leadOne.status else None,
        "two": r.leadTwo.to_dict() if r.leadTwo.status else None,
        "obs": obs,
      }
      hits = tracker.step(f)
      snapshots.append((e.logMonoTime, f, hits))
    elif k == "longitudinalPlan":
      p = e.longitudinalPlan
      stamp = p.deprecated.radarStateMonoTime
      snapshot = next((z for z in reversed(snapshots) if z[0] == stamp), None)
      t = e.logMonoTime * 1e-9
      if prev and e.valid and snapshot and 0 <= e.logMonoTime - stamp < 150_000_000 and 0 < t - prev[0] <= 0.115:
        _, f, hits = snapshot
        cs = recent["carState"][-1].carState
        cc = recent["carControl"][-1].carControl
        if f["valid"] and f["active"] and cc.longActive and not (cs.gasPressed or cs.brakePressed or f["gas"] or f["brake"]):
          extra = second(f, hits, True)
          yield {
            "t": t,
            "dt": t - prev[0],
            "base": p.aTargetBase,
            "one": f["one"],
            "two": f["two"],
            "extra": extra,
            "kind": hits[0][0] if extra else "",
            "speed": p.speeds[0],
            "a": p.accels[0],
            "prior": list(prev[1].accels),
            "follow": p.tFollow,
            "cruise": p.cruiseTarget / 3.6,
          }
      prev = (t, p) if e.valid and len(p.accels) == 17 else None


def estimate(rows):
  """Compare two isolated MPC solves per affected plan with identical initial conditions."""
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, T_IDXS

  times = 10 * (np.arange(17) / 32) ** 2
  mpc = LongitudinalMpc()

  def solve(row, other):
    def lead(data):
      return (
        NS(**data)
        if data
        else NS(
          status=False,
          radar=False,
          radarTrackId=-1,
          dRel=0.0,
          vLead=0.0,
          vRel=0.0,
          vLeadK=0.0,
          aLeadK=0.0,
          aLeadTau=1.5,
          modelProb=0.0,
          jLead=0.0,
          cutOutConfidence=0.0,
          cutOutTime=0.0,
        )
      )

    rs = NS(leadOne=lead(row["one"]), leadTwo=lead(other))
    settings = NS(
      leadAccelResponse=1,
      myDrivingMode=2,
      jerk_factor=1.0,
      comfort_brake=2.4,
      stop_distance=6.0,
      mode="acc",
      v_cruise=row["cruise"],
      stop_dist=1000.0,
      trafficStopDistanceAdjust=0.0,
      lane_change_active=False,
      get_T_FOLLOW=lambda *args: row["follow"],
    )
    mpc.reset()
    mpc.set_cur_state(row["speed"], row["a"])
    mpc.x_sol[:, 1] = row["speed"]
    mpc.set_accel_limits(-1.2, 2.0)
    mpc.prev_a = np.interp(T_IDXS + 0.05, times, row["prior"])
    mpc.update(
      settings,
      False,
      rs,
      row["cruise"],
      *(np.zeros(len(T_IDXS)) for _ in range(4)),
      lead_accel_response_enabled=True,
      lead_gap_enabled=True,
      lead_track_frames=(0, 0),
      moving_lead_enabled=True,
    )
    if mpc.solution_status or not np.all(np.isfinite(mpc.v_solution)):
      raise ArithmeticError("invalid replay solution")
    v = np.interp(0.35, times, np.interp(times, T_IDXS, mpc.v_solution))
    return float(2 * (v - row["speed"]) / 0.35 - row["a"])

  last = None
  offset = 0.0
  for row in rows:
    t = row["t"]
    if last is None or abs(t - last - row["dt"]) > 1e-6:
      offset = 0.0
    last = t
    if row["extra"] is None:
      offset = 0.0
      continue
    baseline = solve(row, row["two"])
    delta = solve(row, row["extra"]) - baseline
    offset = bounded_extra(offset, delta, row["dt"])
    yield (t, row["kind"], row["extra"]["radarTrackId"], row["base"], row["base"] + delta, row["base"] + offset, baseline - row["base"])


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("rlog", type=Path)
  args = parser.parse_args()
  writer = csv.writer(sys.stdout)
  writer.writerow(("monotonic_s", "candidate", "track_id", "logged_base", "additional_raw", "additional_bounded", "reference_error"))
  plans = list(frames(read_log(args.rlog)))
  if not plans:
    parser.error("No active plans with synchronized radar timestamps in this segment")
  writer.writerows(estimate(plans))
  print(f"{len(plans)} synchronized plans", file=sys.stderr)


if __name__ == "__main__":
  main()
