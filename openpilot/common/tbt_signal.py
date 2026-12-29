"""Kick steering admission travels with the current car state, never the persisted lamp mask."""

BT_LEFT, BT_RIGHT, TBT_RIGHT = 1, 2, 3


def lane_input(cs, now):
  source = getattr(cs, 'kickLaneRequest', 0)
  sent = getattr(cs, 'kickLaneRequestMonoTime', 0)
  if source in (BT_LEFT, BT_RIGHT, TBT_RIGHT) and sent > 0 and 0 <= now - sent * 1e-9 < .2:
    return source
  return 0
