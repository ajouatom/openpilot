from datetime import UTC, datetime
from zoneinfo import ZoneInfo

import pytest

from opendbc.car.hyundai.carstate import CarState


CLOCK = dict(YEAR=26, MONTH=12, DATE=30, HOURS=7, MINUTES=4, SECONDS=12)


def clock():
  cs = CarState.__new__(CarState)
  cs.time_zone = None
  cs.time_zones = {410: ZoneInfo("Asia/Seoul"), 840: ZoneInfo("America/New_York")}
  return cs


@pytest.mark.parametrize("unknown", [0, 1023])
def test_country_arrives_after_clock(unknown):
  cs = clock()
  assert cs._local_time_ms(CLOCK, unknown) == 0
  expected = datetime(2026, 12, 29, 22, 4, 12, tzinfo=UTC).timestamp() * 1000
  assert cs._local_time_ms(CLOCK, 410) == expected
  assert cs._local_time_ms(CLOCK, unknown) == expected
  assert cs._local_time_ms(dict(CLOCK, MONTH=0), 410) == 0


def test_unmapped_country_does_not_latch_utc():
  cs = clock()
  utc = cs._local_time_ms(CLOCK, 999)
  assert utc == datetime(2026, 12, 30, 7, 4, 12, tzinfo=UTC).timestamp() * 1000
  assert cs._local_time_ms(CLOCK, 410) == utc - 9 * 3600000


def test_missing_zone_and_daylight_saving():
  cs = clock()
  del cs.time_zones[410]
  assert cs._local_time_ms(CLOCK, 410) == 0
  for month, hour in ((12, 12), (7, 11)):
    expected = datetime(2026, month, 30, hour, 4, 12, tzinfo=UTC).timestamp() * 1000
    assert cs._local_time_ms(dict(CLOCK, MONTH=month), 840) == expected
