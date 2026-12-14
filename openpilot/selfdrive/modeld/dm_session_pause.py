"""In-process inference pause for dmonitoringmodeld while the three-CANCEL session marker is set.

The manager keeps the DM model process alive for the whole drive (process_config.enable_dm_model ignores the
session marker). Starting it again mid-drive forks the live manager, and on the C4 that fork froze the manager
loop for 1-24 s (12-14 rlogs, routes 37-39: managerState gaps 1.65-24.71 s -> commIssue / commIssueAvgFreq,
soft disable after re-engaging). Pausing inference leaves the GPU idle like a stopped process, and resuming
needs no relaunch or first-inference warm-up.
"""
import time

SESSION_DISABLED_PARAM = "DriverMonitoringSessionDisabled"
POLL_S = 0.5  # dm2d writes the marker with put_bool_nonblocking; half a second of resume latency is enough


class SessionPause:
  def __init__(self, params, clock=time.monotonic, poll_s=POLL_S):
    self.params, self.clock, self.poll_s = params, clock, poll_s
    self.paused = False
    self.next_poll = float('-inf')

  def update(self) -> bool:
    now = self.clock()
    if now >= self.next_poll:
      self.next_poll = now + self.poll_s
      # Driver View keeps the face preview even while monitoring is session-disabled.
      self.paused = self.params.get_bool(SESSION_DISABLED_PARAM) and not self.params.get_bool("IsDriverViewEnabled")
    return self.paused
