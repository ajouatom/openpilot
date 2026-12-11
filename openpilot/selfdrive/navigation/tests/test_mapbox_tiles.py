from types import SimpleNamespace as NS

import pytest
import requests

from openpilot.selfdrive.navigation.mapbox_tiles import MapboxTiles
from openpilot.selfdrive.navigation.renderer import road_style, MAJOR, MINOR
from openpilot.selfdrive.navigation.tests.test_rendering import field, varint
from openpilot.selfdrive.navigation.vector_tile import decode_roads


@pytest.mark.parametrize('road_class,structure,style', [('motorway', 'bridge', MAJOR), ('service', 'tunnel', MINOR)])
def test_streets_v8_uses_training_style_and_level(road_class, structure, style):
  geometry = b''.join(varint(v) for v in [9, 4096, 0, 10, 0, 8192])
  feature = field(2, b'\x00\x00\x01\x01') + field(3, 2) + field(4, geometry)
  layer = (field(15, 2) + field(1, b'road') + field(2, feature) + field(3, b'class') + field(3, b'structure')
           + field(4, field(1, road_class.encode())) + field(4, field(1, structure.encode())) + field(5, 4096))
  road, = decode_roads(field(3, layer))
  assert road_style(road) == style
  assert road.bridge == (structure == 'bridge') and road.tunnel == (structure == 'tunnel')
  assert road.points.tolist() == [[2048, 0], [2048, 4096]]
  assert not decode_roads(field(3, layer.replace(road_class.encode(), b'railway_'[:len(road_class)])))


def test_mapbox_network_error_never_exposes_key(monkeypatch):
  def fail(*args, **kwargs):
    raise requests.RequestException('url?access_token=secret')
  monkeypatch.setattr(requests, 'Session', lambda: NS(get=fail))
  with pytest.raises(OSError, match='^Mapbox tiles unavailable$'):
    MapboxTiles('secret').get(15, 0, 0)


class _Resp:
  def __init__(self, body):
    self.body = body
  def __enter__(self):
    return self
  def __exit__(self, *a):
    return False
  def raise_for_status(self):
    pass
  def iter_content(self, n):
    yield self.body


def _session(monkeypatch, calls, *, fail=False):
  def get(url, **kwargs):
    calls.append(url)
    if fail:
      raise requests.ConnectionError('url?access_token=secret')
    return _Resp(b'tile:' + url.rsplit('/', 3)[-3].encode() + url.rsplit('/', 1)[-1].encode())
  monkeypatch.setattr(requests, 'Session', lambda: NS(get=get, close=lambda: None))


def test_disk_cache_serves_downloaded_tile_through_network_outage(monkeypatch, tmp_path):
  calls = []
  _session(monkeypatch, calls)
  first = MapboxTiles('secret', cache_dir=tmp_path).get(14, 13970, 6344)
  assert len(calls) == 1 and (tmp_path / '14' / '13970' / '6344.mvt').read_bytes() == first
  # A fresh process with the network down still renders the road from disk, without a request.
  _session(monkeypatch, calls, fail=True)
  assert MapboxTiles('secret', cache_dir=tmp_path).get(14, 13970, 6344) == first
  assert len(calls) == 1
  # Uncached tiles still fail closed without exposing the token.
  with pytest.raises(OSError, match='^Mapbox tiles unavailable$'):
    MapboxTiles('secret', cache_dir=tmp_path).get(14, 1, 1)
  assert not any('secret' in p.name for p in tmp_path.rglob('*'))


def test_disk_cache_expires_and_prunes_oldest(tmp_path):
  from openpilot.selfdrive.navigation import mapbox_tiles as mt
  now = [1_000_000.0]
  cache = mt.TileDiskCache(tmp_path, max_age=100, max_bytes=25, clock=lambda: now[0])
  for i in range(3):
    cache.put(15, i, 0, b'x' * 10)
    os = __import__('os')
    os.utime(cache.path(15, i, 0), (now[0] + i, now[0] + i))
  assert cache.get(15, 0, 0) == b'x' * 10
  cache.prune()   # 30 bytes > 25: the oldest download goes first
  assert cache.get(15, 0, 0) is None and cache.get(15, 2, 0) == b'x' * 10
  now[0] += 150   # every tile now older than max_age: never served, removed
  assert cache.get(15, 2, 0) is None and not cache.path(15, 2, 0).exists()
  cache.prune()
  assert list(tmp_path.rglob('*.mvt')) == []


def test_default_cache_only_on_device(monkeypatch, tmp_path):
  from openpilot.selfdrive.navigation import mapbox_tiles as mt
  monkeypatch.delenv(mt.CACHE_DIR_ENV, raising=False)
  monkeypatch.setattr(mt.Path, 'is_file', lambda self: False)
  assert mt.default_cache_dir() is None
  monkeypatch.setenv(mt.CACHE_DIR_ENV, str(tmp_path))
  assert mt.default_cache_dir() == tmp_path
  monkeypatch.setenv(mt.CACHE_DIR_ENV, '')
  assert mt.default_cache_dir() is None


def test_mapbox_tiles_strips_token_handles_empty_404_and_gzip(monkeypatch, tmp_path):
  import gzip
  seen_params = []

  class _StatusResp(_Resp):
    def __init__(self, status_code, body=b''):
      super().__init__(body)
      self.status_code = status_code

    def raise_for_status(self):
      if self.status_code >= 400:
        raise requests.HTTPError(f'HTTP {self.status_code}')

  def get(url, **kwargs):
    seen_params.append(kwargs.get('params'))
    if url.endswith('/0/0.mvt'):
      return _StatusResp(404, b'{"message":"Tile does not exist"}')
    if url.endswith('/1/1.mvt'):
      return _StatusResp(200, gzip.compress(b'mvt-payload'))
    return _StatusResp(401, b'{"message":"Not Authorized"}')

  monkeypatch.setattr(requests, 'Session', lambda: NS(get=get, close=lambda: None))
  tiles = MapboxTiles('  pk.test-token \n', cache_dir=tmp_path)
  assert tiles.get(15, 0, 0) == b''
  assert tiles.get(15, 1, 1) == b'mvt-payload'
  assert all(p == {'access_token': 'pk.test-token'} for p in seen_params)
  with pytest.raises(OSError, match='^Mapbox tiles unavailable$'):
    tiles.get(15, 2, 2)


@pytest.mark.parametrize('kind', ['truncated', 'corrupt', 'oversized', 'multimember_oversized'])
def test_invalid_or_oversized_gzip_is_not_cached(monkeypatch, tmp_path, kind):
  import gzip
  body = gzip.compress(b'tile')
  if kind == 'truncated':
    body = body[:-4]
  elif kind == 'corrupt':
    body = body[:10] + b'\x07' + body[11:]  # invalid DEFLATE block type
  elif kind == 'oversized':
    body = gzip.compress(b'x' * (1024 * 1024 + 1))
  else:
    body = gzip.compress(b'x' * (512 * 1024)) * 3
  monkeypatch.setattr(requests, 'Session', lambda: NS(get=lambda *a, **kw: _Resp(body), close=lambda: None))
  tiles = MapboxTiles('secret', cache_dir=tmp_path)
  with pytest.raises(OSError):
    tiles.get(15, 1, 1)
  assert not list(tmp_path.rglob('*.mvt'))


def test_gzip_decoded_limit_is_inclusive(monkeypatch):
  import gzip
  payload = b'x' * (1024 * 1024)
  monkeypatch.setattr(requests, 'Session', lambda: NS(get=lambda *a, **kw: _Resp(gzip.compress(payload))))
  assert MapboxTiles('secret', use_default_cache=False).get(15, 1, 1) == payload
