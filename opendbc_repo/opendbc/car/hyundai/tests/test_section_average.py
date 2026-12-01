import pytest

from opendbc.car.hyundai.section_average import SECTION_END_DEBOUNCE_S, SectionAverage


def _drive(avg, speeds_kph, dt=0.05, start_time=0.0, start_distance=0.0, target=88.0, auto_unlock=True):
  """Integrate a speed profile; the allowance caps each step like the section cap does."""
  now, distance = start_time, start_distance
  for requested in speeds_kph:
    avg.update(True, target, now, distance, section_key=80, auto_unlock=auto_unlock)
    allowance = avg.allowance_kph(now, distance)
    speed = min(requested, max(target, allowance))
    now += dt
    distance += speed / 3.6 * dt
  return now, distance


def test_auto_unlock_is_active_immediately_on_entry():
  avg = SectionAverage()
  avg.update(True, 88.0, 0.0, 0.0, section_key=80)
  assert avg.active and avg.unlocked


def test_explicitly_locked_section_never_allows_more_than_the_target():
  avg = SectionAverage()
  now, distance = _drive(avg, [30] * int(60 / 0.05), auto_unlock=False)
  assert avg.bank_seconds(now, distance) > 30
  assert avg.allowance_kph(now, distance) == 0.0


def test_no_bank_means_no_allowance():
  avg = SectionAverage()
  avg.update(True, 88.0, 0.0, 0.0, section_key=80)
  assert avg.allowance_kph(10.0, 88.0 / 3.6 * 10.0) == 0.0


def test_congestion_banks_time_and_allows_more_than_the_target_automatically():
  avg = SectionAverage()
  now, distance = _drive(avg, [30] * int(60 / 0.05), target=88.0)
  assert avg.bank_seconds(now, distance) == pytest.approx(60 - 500 / (88.0 / 3.6), rel=0.01)
  assert avg.allowance_kph(now, distance) > 88.0


def test_running_average_never_exceeds_target_while_spending_the_bank():
  avg = SectionAverage()
  target = 88.0
  now, distance = _drive(avg, [20] * int(90 / 0.05), target=target)
  for _ in range(int(600 / 0.05)):
    avg.update(True, target, now, distance, section_key=80)
    allowance = avg.allowance_kph(now, distance)
    if allowance == 0.0:
      break
    now += 0.05
    distance += min(130.0, max(target, allowance)) / 3.6 * 0.05
    assert distance / now * 3.6 <= target + 0.2
  assert avg.bank_seconds(now, distance) <= 0.5


def test_small_target_ratio_drift_does_not_reset_section_bank():
  avg = SectionAverage()
  avg.update(True, 84.0, 0.0, 0.0, section_key=80)
  avg.update(True, 84.2, 60.0, 30.0 / 3.6 * 60.0, section_key=80)
  assert avg.start_time == 0.0
  assert avg.bank_seconds(60.0, 30.0 / 3.6 * 60.0) > 35.0


def test_section_key_change_resets_section_and_keeps_auto_unlock():
  avg = SectionAverage()
  now, distance = _drive(avg, [30] * int(60 / 0.05), target=88.0)
  avg.update(True, 110.0, now, distance, section_key=100)
  assert avg.unlocked and avg.section_key == 100 and avg.start_time == now
  assert avg.bank_seconds(now, distance) == pytest.approx(0.0)


def test_short_dropout_keeps_the_section_but_a_real_exit_resets():
  avg = SectionAverage()
  avg.update(True, 88.0, 0.0, 0.0, section_key=80)
  avg.update(False, 0.0, 10.0, 100.0)
  avg.update(True, 88.0, 10.0 + SECTION_END_DEBOUNCE_S / 2, 110.0, section_key=80)
  assert avg.active and avg.unlocked and avg.start_time == 0.0
  avg.update(False, 0.0, 20.0, 200.0)
  avg.update(False, 0.0, 20.0 + SECTION_END_DEBOUNCE_S, 210.0)
  assert not avg.active and not avg.unlocked


def test_remaining_distance_shortens_spend_horizon_safely():
  avg = SectionAverage()
  avg.update(True, 88.0, 0.0, 0.0, section_key=80)
  # Bank 5 seconds
  t = 10.0
  d = 88.0 / 3.6 * 5.0
  avg.update(True, 88.0, t, d, section_key=80)
  far_allow = avg.allowance_kph(t, d, remaining_distance=2000.0)
  near_allow = avg.allowance_kph(t, d, remaining_distance=500.0)
  assert near_allow > far_allow > 88.0
