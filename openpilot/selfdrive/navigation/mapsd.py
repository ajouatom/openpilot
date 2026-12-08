#!/usr/bin/env python3
"""Carrot's shared CPU map renderer; model, Web and USB reuse the same image."""
import os
import time

import numpy as np

from openpilot.selfdrive.navigation.helpers import ParkedPosition
from openpilot.selfdrive.navigation.jetlink_demand import jetlink_map_demand
from openpilot.selfdrive.navigation.pmtiles import PMTiles
from openpilot.selfdrive.navigation.preview import write_preview, preview_fresh, WEB_DEMAND_PATH
from openpilot.selfdrive.navigation.renderer import SIZE, MapRenderer, Position
from openpilot.selfdrive.navigation.route import RouteTracker, car_pose, route_coordinates
from openpilot.selfdrive.navigation.vehicle_navi_route import VehicleNaviRouteSynthesizer, write_ramp_status, write_turn_status


def stock_navi_map_active(sm, route_id: int, tracker, fresh_tbt: bool, enabled: bool) -> bool:
  """True when stock-navi 0x2A3 TBT should synthesize a local Mapbox-tile route."""
  if not (enabled and tracker is None and route_id != 0 and fresh_tbt):
    return False
  if (sm.alive.get('carrotNavi', False) and sm.valid.get('carrotNavi', False) and
      getattr(sm['carrotNavi'], 'connected', False)):
    return False
  if not sm.valid.get('carrotMan', False):
    return False
  cm = sm['carrotMan']
  guidance_only = (
    sm.valid.get('carState', False) and
    getattr(sm['carState'], 'vehicleNaviTurnInfo', -1) in (9, 10)
  )
  if not (cm.vehicleNaviAvailable and (cm.xTurnInfo > 0 or guidance_only)):
    return False
  if cm.remote or cm.nGoPosDist > 0 or cm.nGoPosTime > 0:
    return False
  return cm.activeCarrot not in (1, 2, 3)


MAP_RETRY_MIN_SECONDS = 2.
MAP_RETRY_MAX_SECONDS = 30.
MAP_RESET_AFTER_FAILURES = 5


def map_retry_policy(exc: BaseException, failures: int) -> tuple[float, bool]:
  """(retry delay, discard renderer) after the failures-th consecutive map failure.

  A tile download failure (OSError) on a patchy hotspot used to discard the renderer, and with it every decoded
  tile, and publish a black map for 30 s. On 0000039c (2026-11-30) every stock-route render failed this way, so the
  nav model drove 25 minutes on an empty map. Keep the cache across network errors and retry quickly; rebuild
  only for non-network errors or a persistent outage.
  """
  delay = min(MAP_RETRY_MAX_SECONDS, MAP_RETRY_MIN_SECONDS * 2 ** max(0, failures - 1))
  reset = not isinstance(exc, OSError) or failures >= MAP_RESET_AFTER_FAILURES
  return delay, reset


# ATC needs the city-turn angle even when no consumer wants the nav map image (no Jetson/USB GPU attached).
TURN_PROBE_INTERVAL_S = .5


def render_interval(cpu_seconds):
  # At most 10 Hz / approximately 10% of one CPU. A >40 ms render can cause
  # the model's unchanged 500 ms freshness gate to reject the map.
  return max(.1, cpu_seconds * 10)


def main():
  from openpilot.selfdrive.navigation.tiles import RemoteTiles
  from openpilot.selfdrive.navigation.mapbox_tiles import MapboxTiles
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from msgq.visionipc import VisionIpcServer, VisionStreamType
  from openpilot.common.realtime import Ratekeeper
  from openpilot.common.runtime_diagnostics import RuntimeDiagnostics
  from openpilot.common.swaglog import cloudlog

  # Auxiliary work shares only the little cores. Never compete at FIFO priority
  # with camera/control, radar, driving model or DM on cores 4..7.
  if hasattr(os, 'sched_setaffinity'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    allowed = os.sched_getaffinity(0) & {0, 1, 2, 3}
    if allowed:
      os.sched_setaffinity(0, allowed)
    os.nice(15)
  sm = messaging.SubMaster(['carrotMan', 'carrotNavi', 'gpsLocation', 'gpsLocationExternal', 'navRoute', 'navInstructionCarrot', 'carState'])
  position = ParkedPosition()
  server = VisionIpcServer('mapsd')
  server.create_buffers_with_sizes(VisionStreamType.VISION_STREAM_MAP, 4, SIZE, SIZE, SIZE * SIZE, SIZE, SIZE * SIZE)
  server.start_listener()
  params = Params()
  demand_checked, demand = 0., False
  car_heading, route_align = True, True
  vehicle_navi_route_drive = False
  mapbox_token = ''
  archive_created = 0.
  diagnostics = RuntimeDiagnostics('mapsd', cloudlog.event, interval=5.)
  rk = Ratekeeper(10., print_delay_threshold=None)
  route, tracker, archive, renderer = np.empty((0, 2)), None, None, None
  synthesizer = VehicleNaviRouteSynthesizer()
  retry_at = next_render = next_preview = next_turn_probe = 0.
  last_turn_status = last_ramp_status = None
  map_failures = 0
  was_ready = False
  route_id = 0
  image = np.zeros((SIZE, SIZE), np.uint8)
  try:
    while True:
      sm.update(0)
      now = time.monotonic()
      if sm.updated['navRoute'] and sm['navRoute'].carrotRouteId != route_id:
        route_id = sm['navRoute'].carrotRouteId
        route = route_coordinates(sm['navRoute']) if sm.valid['navRoute'] else np.empty((0, 2))
        tracker = RouteTracker(route) if route_id and 2 <= len(route) <= 4096 and np.isfinite(route).all() else None
        synthesizer.reset()
        next_render = 0.
      gps = position.update(sm)
      fresh_tbt = sm.valid['navInstructionCarrot'] and 0 <= now - sm.recv_time['navInstructionCarrot'] < 2.
      # Navigation without usable position/instruction immediately publishes black.
      if now >= demand_checked:
        demand = (params.get_bool('UsbGpuActive') or jetlink_map_demand(now=now) or
                  params.get_int('ClusterHudScreenMode') == 7 or preview_fresh(WEB_DEMAND_PATH))
        try:
          raw_heading = params.get('MapCarHeading')
          heading_mode = raw_heading.decode('utf-8').strip() if isinstance(raw_heading, (bytes, bytearray)) else (str(raw_heading).strip() if raw_heading is not None else '2')
        except Exception:
          heading_mode = '2'
        if heading_mode not in ('0', '1', '2'):
          heading_mode = '2'
        car_heading = heading_mode != '0'
        route_align = heading_mode == '2'
        vehicle_navi_route_drive = params.get_bool('VehicleNaviRouteDrive')
        token = os.environ.get('MAPBOX_TOKEN') or params.get('MapboxPublicKey') or ''
        if isinstance(token, bytes):
          token = token.decode('utf-8')
        if token != mapbox_token or (archive is not None and now - archive_created >= 3600):
          if archive is not None:
            archive.close()
          archive = renderer = None
          synthesizer.reset()
          retry_at = next_render = 0.
          mapbox_token = token
        demand_checked = now + 1.
      stock_navi_mode = stock_navi_map_active(sm, route_id, tracker, fresh_tbt, vehicle_navi_route_drive)
      if not stock_navi_mode:
        synthesizer.reset()
      ready = demand and (tracker is not None or stock_navi_mode) and gps is not None and fresh_tbt
      if stock_navi_mode and not ready and gps is not None and now >= next_turn_probe and now >= retry_at:
        next_turn_probe = now + TURN_PROBE_INTERVAL_S
        try:
          if renderer is None:
            archive = MapboxTiles(mapbox_token) if mapbox_token else PMTiles(RemoteTiles())
            archive_created = now
            renderer = MapRenderer(archive)
          synthesizer.synthesize(gps, sm['navInstructionCarrot'], renderer, now=now)
        except (OSError, ValueError, RuntimeError) as exc:
          map_failures += 1
          delay, reset = map_retry_policy(exc, map_failures)
          cloudlog.warning(f'mapsd: turn probe map unavailable ({type(exc).__name__}: {exc}); '
                           f'retry in {delay:.0f} seconds, failures={map_failures}, reset={reset}')
          if reset:
            if archive is not None:
              archive.close()
            archive = renderer = None
            synthesizer.reset()
          retry_at = time.monotonic() + delay
      if now >= next_render or (was_ready and not ready):
        started, cpu_started = time.monotonic(), time.process_time()
        image.fill(0)
        valid = False
        reason = ('idle' if not demand else 'route' if (tracker is None and not stock_navi_mode)
                  else 'position' if gps is None else 'instruction' if not fresh_tbt else 'tiles')
        rendered_route_points = len(route)
        try:
          if ready and now >= retry_at:
            if renderer is None:
              archive = MapboxTiles(mapbox_token) if mapbox_token else PMTiles(RemoteTiles())
              archive_created = now
              renderer = MapRenderer(archive)
            if tracker is not None:
              advance = gps.speed * max(0., now - gps.time)
              pose = tracker.update_pose(gps.longitude, gps.latitude, advance)
              if pose is not None and car_heading:
                pose = car_pose(pose, gps.longitude, gps.latitude, gps.bearing, gps.speed, advance)
              render_route = tracker.aligned_window(tracker.center, pose[2]) if (pose is not None and route_align) else route
              rendered_route_points = len(render_route)
            else:
              synthesized = synthesizer.synthesize(gps, sm['navInstructionCarrot'], renderer, now=started)
              if synthesized is not None:
                render_route, pose = synthesized
                rendered_route_points = len(render_route)
              else:
                render_route, pose = None, None
            # Fetch only the current view; do not prefetch a whole country/route.
            if pose is not None and render_route is not None:
              lon, lat, bearing = pose
              result = renderer.render(Position(lat, lon, bearing), render_route)
            else:
              result = None
            valid = result is not None and result.valid
            reason = ('ready' if valid else 'route_match' if (tracker is None and pose is None)
                      else 'route_position' if pose is None else 'tiles')
            if valid:
              image = result.image
              map_failures = 0
        except (OSError, ValueError, RuntimeError) as exc:
          map_failures += 1
          delay, reset = map_retry_policy(exc, map_failures)
          cloudlog.warning(f'mapsd: map unavailable ({type(exc).__name__}: {exc}); '
                           f'retry in {delay:.0f} seconds, failures={map_failures}, reset={reset}')
          if reset:
            if archive is not None:
              archive.close()
            archive = renderer = None
            synthesizer.reset()
          retry_at = time.monotonic() + delay
        finished = time.monotonic()
        if finished - started >= .5:
          image.fill(0)
          valid = False
          reason = 'slow'
        cpu = time.process_time() - cpu_started
        next_render = finished + (render_interval(cpu) if valid else max(1., render_interval(cpu)))
        # Timestamp at render START prevents a slow tile request looking fresh.
        server.send(VisionStreamType.VISION_STREAM_MAP, image.tobytes(), rk.frame,
                    route_id, int(started * 1e9))
        if finished >= next_preview:
          write_preview(image, reason=reason)
          next_preview = finished + .5
        diagnostics.record(render_ms=(finished - started) * 1000, cpu_ms=cpu * 1000,
                           context={'map_valid': valid, 'route_points': rendered_route_points, 'interval': render_interval(cpu),
                                    'parked_position_hold': position.held, 'stock_navi_route': stock_navi_mode})
      turn_status = synthesizer.turn_status if stock_navi_mode else None
      if turn_status != last_turn_status:
        write_turn_status(turn_status)
        last_turn_status = turn_status
      ramp_status = synthesizer.ramp_status if stock_navi_mode else None
      if ramp_status != last_ramp_status:
        write_ramp_status(ramp_status)
        last_ramp_status = ramp_status
      was_ready = ready
      rk.keep_time()
  finally:
    if archive is not None:
      archive.close()


if __name__ == '__main__':
  main()
