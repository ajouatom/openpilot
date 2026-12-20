"""Use optional V4 geometry only for drawing. Preserve the camera's depth samples and heights."""
import numpy as np


def apply_scene(renderer, scene):
  x = np.asarray(scene.x, np.float32)
  y = np.asarray([*scene.laneLinesY, *scene.roadEdgesY], np.float32)
  probs = np.asarray(scene.laneLineProbs, np.float32)
  std = np.asarray(scene.roadEdgeStds, np.float32)
  if (x.size != 5 or len(scene.laneLinesY) != 20 or y.size != 30 or probs.size != 4 or std.size != 10 or
      not np.isfinite(np.r_[x, y, probs, std]).all() or not (np.diff(x) > 0).all()):
    return
  lines = [*renderer._lane_lines, *renderer._road_edges]
  if len(lines) != 6 or any(line.raw_points.ndim != 2 or not len(line.raw_points) for line in lines):
    return
  for line, lateral in zip(lines, y.reshape(6, 5), strict=True):
    points = line.raw_points.copy()
    visible = (points[:, 0] >= x[0]) & (points[:, 0] <= x[-1])
    points[visible, 1] = np.interp(points[visible, 0], x, lateral)
    line.raw_points = points
  renderer._lane_line_probs = probs
  renderer._road_edge_stds = std[::5]
