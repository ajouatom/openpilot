"""Short native lamp permissions; the persistent lamp-isolation mask remains."""
import math


def lane_request(journal, now):
  stamp = journal.get('time')
  request = journal.get('tbt_lane_request')
  mask = journal.get('mask', 0)
  if (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp < .2 and
      journal.get('direction') == 2 and type(mask) is int and mask in (2, 3) and
      isinstance(request, str) and 0 < len(request) <= 100):
    return request
  return None


def bluetooth_lane_direction(journal, now):
  """Only a fresh, accepted remote tap can promote its own real lamp to driver input."""
  stamp, direction = journal.get('time'), journal.get('direction')
  request, mask = journal.get('bluetooth_lane_request'), journal.get('mask', 0)
  if (type(stamp) in (int, float) and math.isfinite(stamp) and 0 <= now-stamp < .2 and
      type(direction) is int and direction in (1, 2) and type(mask) is int and mask in (1, 2, 3) and mask & direction and
      isinstance(request, str) and 0 < len(request) <= 100):
    return direction
  return 0
