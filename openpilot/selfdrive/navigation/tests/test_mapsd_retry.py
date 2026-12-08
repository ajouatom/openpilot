import pytest

from openpilot.selfdrive.navigation.mapsd import MAP_RESET_AFTER_FAILURES, MAP_RETRY_MAX_SECONDS, map_retry_policy


def test_network_failures_keep_renderer_and_back_off():
  # A failed Mapbox tile download keeps the decoded-tile cache and retries quickly instead of a 30 s black map.
  delays = []
  for failures in range(1, MAP_RESET_AFTER_FAILURES):
    delay, reset = map_retry_policy(OSError('Mapbox tiles unavailable'), failures)
    assert not reset
    delays.append(delay)
  assert delays == [2., 4., 8., 16.]
  delay, reset = map_retry_policy(OSError('Mapbox tiles unavailable'), MAP_RESET_AFTER_FAILURES)
  assert reset and delay == MAP_RETRY_MAX_SECONDS
  assert map_retry_policy(OSError('x'), 10000) == (MAP_RETRY_MAX_SECONDS, True)


@pytest.mark.parametrize('exc', [ValueError('View requires more than 256 tiles'), RuntimeError('render')])
def test_non_network_failures_still_rebuild(exc):
  delay, reset = map_retry_policy(exc, 1)
  assert reset and delay == 2.
