import asyncio
from datetime import datetime
import io
import json
import os
import tarfile

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer, make_mocked_request
import pytest

from openpilot.selfdrive.carrot.server.features.dashcam import catalog, downloads, paths, routes


def epoch(local):
  return int(datetime.fromisoformat(local).replace(tzinfo=downloads.KST).timestamp())


@pytest.fixture
def recordings(tmp_path, monkeypatch):
  root = tmp_path / "realdata"
  root.mkdir()
  for module in (catalog, paths, routes):
    monkeypatch.setattr(module, "DASHCAM_ROOT", str(root))
  monkeypatch.setattr(routes, "_route_cache", {})
  catalog.invalidate_segment_time_cache()

  def add(segment, end, **files):
    folder = root / segment
    folder.mkdir()
    for name, data in files.items():
      file = folder / name
      file.write_bytes(data)
      os.utime(file, (epoch(end), epoch(end)))
    return folder

  yield add
  catalog.invalidate_segment_time_cache()


def test_range_download_matches_log_only_segments_at_both_edges(recordings):
  route = "00000496--3b77d7a29c"
  for index, minute in enumerate(range(21, 26), start=82):
    recordings(f"{route}--{index}", f"2026-12-11T13:{minute}:13", **{"rlog.zst": str(index).encode()})

  async def exercise():
    app = web.Application()
    routes.register(app)
    query = "start=2026-12-11T13:22&end=2026-12-11T13:24&kind=road&kind=wide&kind=rlog"
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/api/dashcam/routes")
      segment_times = (await response.json())["routes"][0]["segmentTimes"]
      assert segment_times[f"{route}--83"]["startEpoch"] == epoch("2026-12-11T13:21:13")
      response = await client.get(f"/api/dashcam/download-preview?{query}")
      assert response.status == 200
      plan = await response.json()
      names = [f"{route}--{i}" for i in (83, 84, 85)]
      assert [item["segment"] for item in plan["segments"]] == names
      assert plan["included"] == [{
        "startEpoch": epoch("2026-12-11T13:21:13"),
        "endEpoch": epoch("2026-12-11T13:24:13"),
      }]
      assert plan["gaps"] == []
      assert plan["missing"] == {"road": 3, "wide": 3, "rlog": 0}
      assert plan["fileCount"] == 3

      response = await client.get(f"/api/dashcam/download-range?{query}")
      assert response.status == 200
      assert response.headers["Content-Disposition"].endswith('20261211-132400-KST.tar"')
      with tarfile.open(fileobj=io.BytesIO(await response.read())) as archive:
        assert archive.getnames() == [*(f"{name}/rlog.zst" for name in names), "manifest.json"]
        assert [archive.extractfile(f"{name}/rlog.zst").read() for name in names] == [b"83", b"84", b"85"]
        assert json.load(archive.extractfile("manifest.json")) == {**plan, "omittedWhileStreaming": []}

      response = await client.get(f"/api/dashcam/download/{route}--83/rlog")
      assert response.status == 200
      assert await response.read() == b"83"

  asyncio.run(exercise())


def test_recovered_counter_keeps_both_old_routes_visible(recordings):
  newer = "00000010--0000000001"
  old = ["0000000f--fffffffffe", "0000000f--aaaaaaaaaa"]
  for route in old:
    recordings(f"{route}--2", "2026-06-05T10:00:00", **{"rlog.zst": b"log"})
  recordings(f"{newer}--0", "2026-06-04T10:00:00", **{"rlog.zst": b"log"})
  assert [row["route"] for row in catalog.build_routes()] == [newer, *old]


def test_preview_selects_originals_across_routes_and_reports_gaps(recordings):
  recordings("route-a--0", "2026-12-12T00:00:00", **{
    "fcamera.hevc": b"original", "fcamera.mp4": b"copy", "ecamera.hevc": b"wide", "rlog.bz2": b"rlog",
  })
  recordings("route-a--1", "2026-12-12T00:01:00", **{"fcamera.hevc": b"writing", "rlog.lock": b""})
  recordings("route-b--0", "2026-12-12T00:02:00", **{"ecamera.hevc": b"wide"})
  start, end = epoch("2026-12-11T23:59:30"), epoch("2026-12-12T00:01:30")
  plan, members = downloads.range_plan(catalog.build_routes(), start, end, ("road", "wide", "rlog"))
  assert [item["segment"] for item in plan["segments"]] == ["route-a--0", "route-a--1", "route-b--0"]
  assert [(path.name, kind) for path, kind in members] == [
    ("fcamera.hevc", "road"), ("ecamera.hevc", "wide"), ("rlog.bz2", "rlog"), ("ecamera.hevc", "wide"),
  ]
  assert plan["missing"] == {"road": 2, "wide": 1, "rlog": 2}
  assert plan["gaps"] == [{
    "startEpoch": epoch("2026-12-12T00:00:00"), "endEpoch": epoch("2026-12-12T00:01:00"),
  }]

  boundary = epoch("2026-12-12T00:01:00")
  edge_plan, _ = downloads.range_plan(catalog.build_routes(), boundary, end, ("wide",))
  assert [item["segment"] for item in edge_plan["segments"]] == ["route-b--0"]


@pytest.mark.parametrize("delta", [61, 90, 120])
def test_adjacent_indices_leave_a_gap_when_recording_times_are_over_a_minute_apart(recordings, delta):
  end = epoch("2026-12-11T13:22:00")
  next_end = datetime.fromtimestamp(end + delta, downloads.KST).strftime("%Y-%m-%dT%H:%M:%S")
  recordings("route-a--0", "2026-12-11T13:22:00", **{"qcamera.ts": b"video"})
  recordings("route-a--1", next_end, **{"rlog.zst": b"log"})
  gap_end = end + delta - catalog.DASHCAM_SEGMENT_SECONDS

  plan, members = downloads.range_plan(catalog.build_routes(), end, gap_end, ("rlog",))
  assert members == []
  assert plan["segments"] == []
  assert plan["gaps"] == [{"startEpoch": end, "endEpoch": gap_end}]
  assert catalog.compute_segment_times(["route-a--1"], seed_segment="route-a--0") == {
    "route-a--1": {"startEpoch": gap_end, "endEpoch": end + delta},
  }


def test_route_times_use_mixed_sources_and_keep_equal_mtimes_downloadable(recordings):
  recordings("route-a--0", "2026-12-11T13:20:00")
  first = recordings("route-a--1", "2026-12-11T13:22:00", **{
    "qcamera.ts": b"video", "qcamera.mp4": b"converted", "rlog.zst": b"log",
  })
  recordings("route-a--2", "2026-12-11T13:22:00", **{"rlog.bz2": b"log"})
  recordings("route-a--3", "2026-12-11T13:23:00", **{"ecamera.hevc": b"video"})
  recordings("route-a--4", "2026-12-11T13:24:00", **{"qcamera.ts": b""})
  for name in ("qcamera.mp4", "rlog.zst"):
    later = epoch("2026-12-11T13:25:00")
    os.utime(first / name, (later, later))

  segments = catalog.build_routes()[0]["segmentFolders"]
  start, middle, end = (epoch(f"2026-12-11T13:{minute}:00") for minute in (21, 22, 23))
  assert catalog.compute_segment_times(segments) == {
    "route-a--1": {"startEpoch": start, "endEpoch": middle},
    "route-a--2": {"startEpoch": start, "endEpoch": middle},
    "route-a--3": {"startEpoch": middle, "endEpoch": end},
  }
  assert catalog.route_time_bounds(segments) == (start, end)
  assert catalog.route_time_bounds([segments[0], segments[-1]]) == (0, 0)


def test_single_download_preserves_head_and_ranges_and_respects_relevant_locks(recordings):
  segment = "route-a--0"
  folder = recordings(segment, "2026-12-11T13:23:00", **{
    "qcamera.ts": b"video", "qcamera.mp4": b"converted", "qlog.zst": b"quick", "rlog.zst": b"full", "upload.lock": b"",
  })

  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      endpoint = f"/api/dashcam/download/{segment}"
      for kind, filename, data in (("qcamera", "qcamera.ts", b"video"), ("qlog", "qlog.zst", b"quick"), ("rlog", "rlog.zst", b"full")):
        response = await client.get(f"{endpoint}/{kind}")
        assert response.status == 200
        assert response.headers["Content-Disposition"] == f'attachment; filename="{segment}--{filename}"'
        assert await response.read() == data
        response = await client.head(f"{endpoint}/{kind}")
        assert response.status == 200
        assert response.content_length == len(data)
        assert await response.read() == b""
        response = await client.get(f"{endpoint}/{kind}", headers={"Range": "bytes=1-2"})
        assert response.status == 206
        assert await response.read() == data[1:3]

      (folder / "qcamera.ts.lock").touch()
      (folder / "qlog.lock").touch()
      response = await client.get(f"{endpoint}/qcamera")
      assert response.status == 200
      assert await response.read() == b"converted"
      assert (await client.get(f"{endpoint}/qlog")).status == 404
      assert (await client.get(f"{endpoint}/rlog")).status == 200

      (folder / "rlog.lock").touch()
      for kind in ("qcamera", "qlog", "rlog"):
        assert (await client.get(f"{endpoint}/{kind}")).status == 404
      (folder / "rlog.lock").unlink()
      assert (await client.get(f"{endpoint}/rlog")).status == 200

      assert (await client.get(f"{endpoint}/driver")).status == 404  # RecordFront off: nothing recorded
      (folder / "dcamera.hevc").write_bytes(b"driver")
      response = await client.get(f"{endpoint}/driver")
      assert response.status == 200
      assert response.headers["Content-Disposition"] == f'attachment; filename="{segment}--dcamera.hevc"'
      assert await response.read() == b"driver"

  asyncio.run(exercise())


def test_range_artifact_respects_locks_that_appear_after_planning(recordings):
  folder = recordings("route-a--0", "2026-12-11T13:23:00", **{
    "fcamera.hevc": b"video", "rlog.zst": b"log", "upload.lock": b"",
  })
  start, end = epoch("2026-12-11T13:22:00"), epoch("2026-12-11T13:23:00")
  plan, paths = downloads.range_plan(catalog.build_routes(), start, end, ("road", "rlog"))
  assert plan["fileCount"] == 2

  (folder / "fcamera.lock").touch()
  with pytest.raises(FileNotFoundError):
    downloads._open_recording(paths[0][0])
  log, _ = downloads._open_recording(paths[1][0])
  with log:
    assert log.read() == b"log"


def test_range_rejects_bad_inputs_and_reports_empty_selection(recordings):
  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      valid = "start=2026-12-11T13:22&end=2026-12-11T13:24"
      for query in (valid, f"{valid}&kind=../../rlog", f"{valid}&kind=qlog", f"{valid.replace('13:24', '13:22')}&kind=rlog"):
        assert (await client.get(f"/api/dashcam/download-preview?{query}")).status == 400
      response = await client.get(f"/api/dashcam/download-preview?{valid}&kind=rlog")
      assert (await response.json())["fileCount"] == 0
      assert (await client.get(f"/api/dashcam/download-range?{valid}&kind=rlog")).status == 404
      assert (await client.get("/api/dashcam/download/bad%2Fpath--1/rlog")).status == 400

  asyncio.run(exercise())


def test_download_ignores_symlink_sources(tmp_path, recordings):
  folder = recordings("route-a--0", "2026-12-11T13:23:00", **{"rlog.zst": b"legitimate"})
  outside = tmp_path / "outside"
  outside.write_bytes(b"outside root")
  try:
    (folder / "fcamera.hevc").symlink_to(outside)
    (folder.parent / "alias--0").symlink_to(folder, target_is_directory=True)
  except OSError as error:
    pytest.skip(f"cannot create symlinks: {error}")
  plan, members = downloads.range_plan(catalog.build_routes(), epoch("2026-12-11T13:22"), epoch("2026-12-11T13:24"), ("road", "rlog"))
  assert [(path.name, kind) for path, kind in members] == [("rlog.zst", "rlog")]
  assert plan["missing"] == {"road": 1, "rlog": 0}
  with pytest.raises(web.HTTPNotFound):
    downloads._segment_folder("alias--0")
  with pytest.raises(OSError):
    downloads._open_recording(folder / "fcamera.hevc")


def test_single_download_uses_the_recording_and_checks_byte_ranges(recordings):
  recordings("route--0", "2026-12-11T13:23:00", **{"fcamera.hevc": b"12345678", "fcamera.hevc.gz": b"other"})

  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      endpoint = "/api/dashcam/download/route--0/road"
      original = await client.get(endpoint, headers={"Accept-Encoding": "gzip"})
      assert "Content-Encoding" not in original.headers
      assert await original.read() == b"12345678"
      etag = original.headers["ETag"]
      for invalid in ("bytes=-0", "bytes=-00", "bytes=8-", "bytes=7-6", "bytes=0-1,2-3", "bytes=999999999999999999999999-"):
        response = await client.get(endpoint, headers={"Range": invalid})
        assert response.status == 416
        assert response.headers["Content-Range"] == "bytes */8"
        assert await response.read() == b""
      for value in ("bytes=-2", "bytes=6-999", "bytes=6-"):
        partial = await client.get(endpoint, headers={"Range": value, "If-Range": etag})
        assert partial.status == 206
        assert partial.headers["Content-Range"] == "bytes 6-7/8"
        assert await partial.read() == b"78"
      stale = await client.get(endpoint, headers={"Range": "bytes=6-", "If-Range": '"stale"'})
      assert stale.status == 200
      assert await stale.read() == b"12345678"
      assert (await client.get(endpoint, headers={"If-None-Match": etag})).status == 304
      assert (await client.get(endpoint, headers={"If-Match": '"stale"'})).status == 412
      assert (await client.get(endpoint, headers={"If-Modified-Since": original.headers["Last-Modified"]})).status == 304

  asyncio.run(exercise())


@pytest.mark.parametrize("replacement", ["symlink", "lock"])
def test_single_download_revalidates_after_selection(recordings, monkeypatch, replacement):
  folder = recordings("route--0", "2026-12-11T13:23:00", **{"fcamera.hevc": b"road", "rlog": b"other"})
  if replacement == "symlink" and os.name == "nt":
    try:
      (folder / "probe").symlink_to(folder / "rlog")
    except OSError as exc:
      if exc.winerror == 1314:
        pytest.skip("Creating symlinks requires Windows Developer Mode or elevation")
      raise
  select = downloads._recorded_artifacts

  def replace_after_selection(segment, kinds):
    selected = select(segment, kinds)
    if replacement == "symlink":
      (folder / "fcamera.hevc").unlink()
      (folder / "fcamera.hevc").symlink_to(folder / "rlog")
    else:
      (folder / "fcamera.lock").touch()
    return selected

  monkeypatch.setattr(downloads, "_recorded_artifacts", replace_after_selection)

  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      response = await client.get("/api/dashcam/download/route--0/road")
      assert response.status == 404

  asyncio.run(exercise())


def test_invalid_source_epoch_and_ambiguous_range_boundaries(recordings):
  folder = recordings("route--0", "2026-12-11T13:23:00", **{"qcamera.ts": b"video", "rlog": b"log"})
  os.utime(folder / "qcamera.ts", (0, 0))

  async def exercise():
    app = web.Application()
    routes.register(app)
    async with TestClient(TestServer(app)) as client:
      query = "start=2026-12-11T13:22&end=2026-12-11T13:24&kind=rlog"
      preview = await client.get(f"/api/dashcam/download-preview?{query}")
      assert (await preview.json())["fileCount"] == 1
      for invalid in (query + "&start=invalid", query + "&end=2026-12-11T13:25", query.replace("12-11", "02-29"),
                      query.replace("13:22", "13:22:60"), query.replace("13:22", "13:25")):
        for endpoint in ("download-preview", "download-range"):
          assert (await client.get(f"/api/dashcam/{endpoint}?{invalid}")).status == 400
      early = await client.get(f"/api/dashcam/download-range?{query.replace('2026-12-11T13:22', '0001-01-01T00:00')}")
      assert early.status == 200
      assert "carrot-00010101-000000_" in early.headers["Content-Disposition"]
      await early.read()

  asyncio.run(exercise())


def test_download_closes_the_file_on_disconnect(recordings, monkeypatch):
  recordings("route--0", "2026-12-11T13:23:00", **{"fcamera.hevc": b"video"})
  opened = []
  original = downloads._open_recording

  def track_open(path):
    file, details = original(path)
    opened.append(file)
    return file, details

  async def disconnect(self, data):
    raise ConnectionResetError

  async def prepare(self, request):
    pass

  monkeypatch.setattr(downloads, "_open_recording", track_open)
  monkeypatch.setattr(web.StreamResponse, "prepare", prepare)
  monkeypatch.setattr(web.StreamResponse, "write", disconnect)

  async def exercise():
    request = make_mocked_request("GET", "/", match_info={"segment": "route--0", "kind": "road"})
    with pytest.raises(ConnectionResetError):
      await downloads.download_artifact(request)
    request = make_mocked_request("GET", "/?start=2026-12-11T13:22&end=2026-12-11T13:24&kind=road")
    with pytest.raises(ConnectionResetError):
      await downloads.download_range(request, catalog.build_routes)
    assert len(opened) == 2 and all(file.closed for file in opened)

  asyncio.run(exercise())


def test_camera_lock_never_caches_the_in_progress_timestamp(recordings):
  folder = recordings("route--0", "2026-12-11T13:21:00", **{"fcamera.hevc": b"video", "fcamera.lock": b""})
  start, end = epoch("2026-12-11T13:22:00"), epoch("2026-12-11T13:23:00")
  routes_index = catalog.build_routes()
  assert not downloads.range_plan(routes_index, start, end, ("road",))[1]
  os.utime(folder / "fcamera.hevc", (end, end))
  (folder / "fcamera.lock").unlink()
  assert downloads.range_plan(routes_index, start, end, ("road",))[1] == [(folder / "fcamera.hevc", "road")]


def test_late_clock_correction_overrides_cached_mtime_without_touching_log(recordings):
  name = "00000010--0123456789--0"
  folder = recordings(name, "2026-06-01T12:00:00", **{"qcamera.ts": b"original"})
  original = (folder / "qcamera.ts").stat().st_mtime_ns
  old = catalog.route_time_bounds([name])
  for raw in (b"bad", b"1760000060 1760000000", b"9999999900 9999999960"):
    os.setxattr(folder, "user.carrot.clock", raw)
    assert catalog.route_time_bounds([name]) == old
  os.setxattr(folder, "user.carrot.clock", b"1760000000 1760000014")
  assert catalog.route_time_bounds([name]) == (1760000000, 1760000014)
  assert catalog.compute_segment_times([name])[name] == {"startEpoch": 1760000000, "endEpoch": 1760000014}
  assert (folder / "qcamera.ts").stat().st_mtime_ns == original
