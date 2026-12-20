"""Display-only Parallax geometry. Do not replace the model fields planners consume."""
import numpy as np


def publish_horn(model, values):
  from jetlink.parallax_wire import HORN_T
  if values.shape == (len(HORN_T),) and np.all((values >= 0.) & (values <= 1.)):
    model.modelRequests = dict(t=list(HORN_T), hornProbs=values.tolist())


def publish_scene(model, values):
  from jetlink.parallax_wire import SCENE_FIELDS, SCENE_SIZE
  if values.shape != (SCENE_SIZE,) or not np.isfinite(values).all() or not (np.diff(values[:5]) > 0).all():
    return
  offset, fields = 0, {}
  for key, count in SCENE_FIELDS:
    fields[key] = values[offset:offset + count]
    offset += count
  for key in ('lane_prob', 'lead_prob'):
    if np.any((fields[key] < 0) | (fields[key] > 1)):
      return
  if (fields['lane_std'] < 0).any() or (fields['edge_std'] < 0).any():
    return
  leads = [dict(prob=float(prob), t=[0., 2., 4., 6., 8., 10.], x=x.tolist(), y=y.tolist(), v=v.tolist(), a=a.tolist())
           for prob, (x, y, v, a) in zip(fields['lead_prob'], fields['lead'].reshape(3, 6, 4).transpose(0, 2, 1), strict=True)]
  model.parallaxScene = dict(x=fields['x'].tolist(), laneLinesY=fields['lane_y'].tolist(),
                             laneLineStds=fields['lane_std'].tolist(), laneLineProbs=fields['lane_prob'].tolist(),
                             roadEdgesY=fields['edge_y'].tolist(), roadEdgeStds=fields['edge_std'].tolist(), leads=leads)
