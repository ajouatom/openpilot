"""Nonblocking model map input. Unsupported driving models do no map work."""
import time

import numpy as np

from openpilot.selfdrive.navigation.helpers import NavigationInputTracker, VALHALLA_COMMAND_COUNT
from openpilot.selfdrive.navigation.odin import encode_nav_instruction


class MapInput:
  def __init__(self, *, nav_command_enabled: bool | None = None):
    self.client = None
    self.retry_at = 0.
    self.image = None
    self.image_time = 0.
    self.image_time_ns = 0
    self.route_time = 0
    self.instruction_route = None
    self.nav_tracker = NavigationInputTracker()
    # Preserve carrot-wip's existing command input. NavModelCommand belongs
    # to another branch and is not a registered parameter here.
    self._commands_enabled = True if nav_command_enabled is None else nav_command_enabled

  def _poll_commands_enabled(self, now: float) -> bool:
    return self._commands_enabled

  def update(self, model, sm, speed):
    # Jetlink can join or fall back inside run(), after this frame's inputs
    # are collected. Keep the external linear and internal log vectors separate.
    internal = getattr(model, 'small', model)
    k_nav = getattr(internal, 'k_navigation', False)
    if not k_nav and 'nav_map' not in getattr(model, 'views', {}):
      self.image = None
      self.nav_tracker.reset()
      return {}
    note_map = getattr(model, "set_nav_metadata", None)
    if note_map is not None:
      note_map(None)
    now = time.monotonic()
    if self.client is None:
      from msgq.visionipc import VisionIpcClient, VisionStreamType
      self.client = VisionIpcClient('mapsd', VisionStreamType.VISION_STREAM_MAP, True)
    if not self.client.is_connected() and now >= self.retry_at:
      self.client.connect(False)
      self.retry_at = now + 1.
    if self.client.is_connected():
      buf = self.client.recv(0)
      if buf is not None:
        self.image = None
        if (buf.width, buf.height) == (256, 256) and len(buf.data) >= 65536:
          self.image = np.frombuffer(buf.data, np.uint8, count=65536).reshape(256, 256).copy()
          self.image_time_ns = int(self.client.timestamp_eof)
          self.image_time = self.image_time_ns * 1e-9
          self.route_time = self.client.timestamp_sof
    result = {}
    if sm.valid['navInstructionCarrot'] and 0 <= now - sm.recv_time['navInstructionCarrot'] < 2:
      route = sm['navRoute'].carrotRouteId if sm.valid['navRoute'] else None
      if route != self.instruction_route:
        self.nav_tracker.reset()
        self.instruction_route = route
      nav_map_valid = (
        self.image is not None and 0 <= now - self.image_time < .5
        and self.route_time != 0 and self.route_time == sm['navRoute'].carrotRouteId and sm.valid['navRoute']
      )
      if self._poll_commands_enabled(now):
        if k_nav:
          ni = sm['navInstructionCarrot']
          result['k_navigation'] = encode_nav_instruction(
            ni.maneuverType, ni.maneuverModifier, float(ni.maneuverDistance),
            distance_mode='log1p', include_destination=True,
          )
        result['navigation'] = self.nav_tracker.update(
          sm['navInstructionCarrot'].allManeuvers,
          max(0., speed) * (now - sm.recv_time['navInstructionCarrot']),
          now,
          speed,
          nav_map_valid=nav_map_valid,
        )
      else:
        self.nav_tracker.reset()
        result['navigation'] = np.zeros(VALHALLA_COMMAND_COUNT + 1, dtype=np.float32)
      if nav_map_valid:
        result['nav_map'] = self.image
        if note_map is not None:
          note_map((int(self.route_time), self.image_time_ns,
                    min(self.image_time_ns + 500_000_000, int((sm.recv_time['navInstructionCarrot'] + 2.) * 1e9))))
    else:
      self.nav_tracker.reset()
    return result
