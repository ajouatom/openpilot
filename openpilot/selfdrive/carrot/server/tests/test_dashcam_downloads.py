import asyncio
from datetime import datetime
import io
import json
import os
import tarfile

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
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
