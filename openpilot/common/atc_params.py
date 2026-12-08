RIGHT_LANE_CHANGE_MAX_M = 2000
RIGHT_LANE_CHANGE_LOCAL_MAX_M = 500


def right_lane_change_distance(params, *, highway=False, stock_navi=False):
  """Read metres, including the legacy toggle used by Carrot navigation."""
  key = "VehicleNaviAtcRightLaneChange" if stock_navi else "AutoTurnControlRightLaneChange"
  distance = params.get_int(key)
  if not stock_navi and distance == 1:
    return 250
  if not 0 <= distance <= RIGHT_LANE_CHANGE_MAX_M:
    return 0
  return distance if highway else min(distance, RIGHT_LANE_CHANGE_LOCAL_MAX_M)


def migrate_atc_params(params):
  """Convert the retired mode and the former add-on toggle before defaults."""
  key = "AutoTurnControlRightLaneChange"
  if params.get_int("AutoTurnControl") == 4:
    # Write the add-on first so interruption leaves the migration retryable.
    if params.get(key) is None:
      params.put_int(key, 250)
    params.put_int("AutoTurnControl", 1)
  if params.get_int(key) == 1:
    params.put_int(key, 250)
