"""Mapbox Streets v8 tiles for the same CPU road renderer; no extra GL/GPU work."""
import gzip
import io
import os
import time
import zlib
from pathlib import Path

import requests

# Downloaded tiles are kept on the comma so a patchy hotspot does not blank the nav model's map on roads already
# driven (0000039c, 2026-11-30: every stock-route render failed on tile downloads). Tiles are served from disk
# while younger than CACHE_MAX_AGE_SECONDS and re-downloaded afterwards; expired tiles are never used.
CACHE_DIR_ENV = 'CARROT_MAP_TILE_CACHE'
CACHE_MAX_AGE_SECONDS = 30 * 24 * 3600
CACHE_MAX_BYTES = 500 * 1024 * 1024
CACHE_PRUNE_EVERY_WRITES = 200
MAX_TILE_BYTES = 1024 * 1024


def default_cache_dir() -> Path | None:
  override = os.environ.get(CACHE_DIR_ENV)
  if override is not None:
    return Path(override) if override else None
  return Path('/data/media/0/carrot/map_tiles') if Path('/TICI').is_file() else None


class TileDiskCache:
  """Bounded on-disk store of raw .mvt tiles keyed by zoom/x/y (never by token)."""

  def __init__(self, root: Path, *, max_age=CACHE_MAX_AGE_SECONDS, max_bytes=CACHE_MAX_BYTES, clock=time.time):
    self.root = Path(root)
    self.max_age = max_age
    self.max_bytes = max_bytes
    self.clock = clock
    self.writes = 0
    self.root.mkdir(parents=True, exist_ok=True)
    self.prune()

  def path(self, zoom, x, y) -> Path:
    return self.root / str(int(zoom)) / str(int(x)) / f'{int(y)}.mvt'

  def get(self, zoom, x, y) -> bytes | None:
    path = self.path(zoom, x, y)
    try:
      if self.clock() - path.stat().st_mtime >= self.max_age:
        path.unlink(missing_ok=True)
        return None
      return path.read_bytes()
    except OSError:
      return None

  def put(self, zoom, x, y, data: bytes) -> None:
    path = self.path(zoom, x, y)
    tmp = path.with_name(f'.{path.name}.{os.getpid()}.tmp')
    try:
      path.parent.mkdir(parents=True, exist_ok=True)
      tmp.write_bytes(data)
      os.replace(tmp, path)
    except OSError:
      tmp.unlink(missing_ok=True)
      return
    self.writes += 1
    if self.writes % CACHE_PRUNE_EVERY_WRITES == 0:
      self.prune()

  def prune(self) -> None:
    """Drop expired tiles, then the oldest downloads until the store fits max_bytes."""
    now = self.clock()
    entries = []
    for path in self.root.rglob('*.mvt'):
      try:
        st = path.stat()
      except OSError:
        continue
      if now - st.st_mtime >= self.max_age:
        path.unlink(missing_ok=True)
      else:
        entries.append((st.st_mtime, st.st_size, path))
    total = sum(size for _, size, _ in entries)
    for _, size, path in sorted(entries):
      if total <= self.max_bytes:
        break
      path.unlink(missing_ok=True)
      total -= size


class MapboxTiles:
  min_zoom, max_zoom = 0, 16

  def __init__(self, token, cache_dir: Path | None = None, *, use_default_cache=True):
    self.token = token.strip() if isinstance(token, str) else token
    self.session = requests.Session()
    root = cache_dir if cache_dir is not None else (default_cache_dir() if use_default_cache else None)
    self.cache = None
    if root is not None:
      try:
        self.cache = TileDiskCache(root)
      except OSError:
        self.cache = None

  def get(self, zoom, x, y):
    if self.cache is not None:
      cached = self.cache.get(zoom, x, y)
      if cached is not None:
        return cached
    data = self._download(zoom, x, y)
    if self.cache is not None:
      self.cache.put(zoom, x, y, data)
    return data

  def _download(self, zoom, x, y):
    url = f'https://api.mapbox.com/v4/mapbox.mapbox-streets-v8/{zoom}/{x}/{y}.mvt'
    try:
      started = time.monotonic()
      with self.session.get(url, params={'access_token': self.token}, timeout=(3, 5), stream=True) as response:
        if getattr(response, 'status_code', 200) == 404:
          # Mapbox Streets v8 returns 404 for empty tiles (e.g., water or areas with no vector features).
          return b''
        response.raise_for_status()
        body = bytearray()
        for chunk in response.iter_content(65536):
          body.extend(chunk)
          if len(body) > MAX_TILE_BYTES or time.monotonic() - started > 8:
            raise OSError('Map tile response exceeds limits')
        data = bytes(body)
        if data[:2] == b'\x1f\x8b':
          try:
            # Bound the decoded allocation too, including concatenated gzip members.
            with gzip.GzipFile(fileobj=io.BytesIO(data)) as compressed:
              data = compressed.read(MAX_TILE_BYTES + 1)
          except (OSError, EOFError, zlib.error):
            raise OSError('Mapbox tiles unavailable') from None
          if len(data) > MAX_TILE_BYTES:
            raise OSError('Map tile response exceeds limits')
        return data
    except requests.RequestException:
      # requests errors can contain the private access-token query string.
      raise OSError('Mapbox tiles unavailable') from None

  def close(self):
    self.session.close()
