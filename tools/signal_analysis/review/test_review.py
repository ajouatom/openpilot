"""Synthetic diagnostics, including a stalled consumer. No messaging or vehicle required."""

import json
import time
from copy import deepcopy
from types import SimpleNamespace as NS

import numpy as np
import pytest

from .approach import Reading, StopMemory, spots
from .heads import category, read, tail_pattern
from .lane import project_target
from .observe import Review
from .transport import PAINT, UPPER, Channel
from .worker import SIZE, context, run


def test_intervention_and_camera_gaps():
    m = StopMemory()
    im = np.zeros((340, 530, 3), np.uint8)
    im[168, 204, 2] = 220
    lamp = Reading(602.0, 247.0, 28.0)
    assert not m.step(0.0, 8.0, True, False, False, lamp, im)
    im[5, 5, 0] = 40
    assert m.step(0.05, 8.0, True, True, False, lamp, im)
    assert m.step(0.20, 8.0, True, False, False, None, None)
    assert not m.step(0.25, 8.0, False, True, False, lamp, im)
    assert not m.step(0.30, 8.0, True, True, False, None, None)
    im[5, 5, 0] = 60
    assert m.step(0.35, 8.0, True, True, False, lamp, im)
    assert not m.step(0.40, 8.0, True, False, True, None, None)
    assert not m.step(0.8, 8.0, True, False, False, None, None)


def test_unrelated_red_not_a_tail():
    assert (
        category([680, 301, 713, 313], [610, 308, 630, 317], True) == "same-row-unknown"
    )
    assert not tail_pattern(np.ones((370, 610), bool), NS(radar_ok=False))


def test_projection_requires_unique_target():
    pair = np.array([[615.0, 290.0], [694.0, 290.0]])
    lane = 628.0, 375.0, 628.0, 3.0
    assert project_target(pair, 24, lane)[0] == 0
    assert project_target(pair + [90.0, 0.0], 24, lane) is None
    assert project_target(np.array([[615, 290], [617, 290]]), 24, lane) is None


def test_distinguish_slots_without_guessing_direction():
    im = np.zeros(UPPER, np.uint8)
    x, y, w = 600, 200, 40
    im[138:143, 216:221, 1] = 200
    h = read(im, (x, y, w))
    assert h.inner and not h.outer and h.arrow == "unknown"
    im[138:143, 228:233, 1] = 200
    h = read(im, (x, y, w))
    assert h.inner and h.outer


def test_read_only_and_reset():
    observer = Review()
    c = NS(
        eligible=True,
        speed=0.0,
        left=False,
        right=False,
        radar_ok=False,
        plan=False,
        green=False,
    )
    image = np.zeros(UPPER, np.uint8)
    tracks = [dict(box=[615, 290, 639, 300], raw="red")]
    ref = deepcopy(tracks)
    for i in range(15):
        result = observer.step(0.05 * i, image, tracks, c)
        assert not result["aligned"] and result["red_conflict"]
    assert not np.any(image) and tracks == ref
    assert observer.step(0.8, image, tracks, NS(eligible=False)) == {}
    assert observer.at_rest is None and observer.approach is None
    assert not spots(image)[1]


def test_no_backlog_or_stale_replay():
    class Pipe:
        def recv(self, n):
            raise BlockingIOError

    ch = Channel()
    ch.proc = object()
    ch.sock = Pipe()
    ch.offer(None, None, False)
    assert ch.skipped == 1 and ch.busy
    ch.busy = False
    ch.offer(None, dict(timestamp_eof=0), False)
    assert ch.skipped == 2
    assert not ch.busy


def test_only_fresh_tracks_and_no_shared_edits():
    sent = []
    ch = Channel()
    ch.proc = object()
    ch.sock = NS(send=sent.append)
    ch.busy = False
    ch.upper = np.empty(UPPER, np.uint8)
    ch.paint = np.empty(PAINT, np.uint8)
    rgb = np.zeros((760, 1344, 3), np.uint8)
    rgb[60, 400, 0] = 255
    track = dict(
        age=0, observations=3, evidence=dict(raw="red"), box=[600, 285, 640, 300]
    )
    a = dict(
        session="test",
        timestamp_eof=time.monotonic_ns(),
        frame_id=3,
        tracks=[track, dict(track, age=1), dict(track, observations=2)],
    )
    ref = deepcopy(a)
    ch.offer(rgb, a, True)
    assert len(json.loads(sent[0])[4]) == 1 and a == ref and ch.busy
    assert ch.upper[0, 0, 0] == 255 and not np.shares_memory(ch.upper, rgb)


class Messages(dict):
    def __init__(self, speed):
        super().__init__(
            carState=NS(
                canValid=True,
                gearShifter="drive",
                gasPressed=False,
                steeringPressed=False,
                brakePressed=False,
                vEgo=speed,
                leftBlinker=False,
                rightBlinker=False,
            ),
            longitudinalPlan=NS(
                signalDetectionSuspended=False,
                xState=3,
                trafficState=1,
                signalObservationColor=1,
            ),
            radarState=NS(leadOne=NS(status=False, dRel=0, vRel=0)),
        )
        self.valid = {k: True for k in self}
        self.valid["liveCalibration"] = False
        self.update(0)

    def update(self, _):
        self.logMonoTime = {k: time.monotonic_ns() for k in self}


@pytest.mark.parametrize("speed", [0.0, 8.0])
def test_ack_only_and_no_camera_in_events(speed):
    sm = Messages(speed)
    assert not context(sm, (time.monotonic_ns() * 1e-9) + 1).eligible
    ack = []
    events = []
    messages = iter(
        [json.dumps(["test", time.monotonic_ns(), 7, False, [], 0]).encode(), b""]
    )
    run(
        NS(send=ack.append, recv=lambda n: next(messages)),
        bytearray(SIZE),
        sm,
        lambda name, **data: events.append(data),
    )
    assert ack == [b"+", b"+"]
    assert len(events) == 1 and events[0]["diagnostic_only"]
    assert len(json.dumps(events[0])) < 1024


def _lamp_fixture(counter):
    image = np.full((340, 530, 3), 160, np.uint8)
    for x in (210, 230):
        image[140:144, x - 1 : x + 8] = [46, 44, 32]
        image[140:143, x : x + 2] = [90, 72, 114]
    image[18, 0] = counter
    return image


@pytest.mark.parametrize(
    "fault",
    [
        "green",
        "frozen",
        "gap",
        "conflict",
        "single",
        "missing",
        "left_only",
        "grey",
        "jump",
        "clean",
    ],
)
def test_extra_red_needs_two_independent_views(monkeypatch, fault):
    from . import recheck

    monkeypatch.setattr(recheck, "follow", lambda _, pos, fixed: pos)
    m = recheck.Recheck()
    pt = [210.0, 142.0, 20.0]
    assert not m.step(10.0, _lamp_fixture(1), "paired", "init", pt, False)
    assert not m.step(10.08, _lamp_fixture(2), "none", "visible", pt, False)
    image = _lamp_fixture(2 if fault == "frozen" else 3)
    if fault == "left_only":
        image[:, 226:244] = 100
    if fault == "grey":
        image[:] = image[:, :, 1:2]
    copied = image.copy()
    result = m.step(
        10.40 if fault == "gap" else 10.16,
        None if fault == "missing" else image,
        "single" if fault == "single" else "none",
        "conflict" if fault == "conflict" else "visible",
        [180.0, 142.0, 20.0] if fault == "jump" else pt,
        fault == "green",
    )
    assert result is (fault == "clean")
    assert np.array_equal(image, copied)


def test_extra_frames_are_logged_without_replacing_stop_evidence(monkeypatch):
    sm = Messages(8.0)
    events = []
    msg = json.dumps(["drive", time.monotonic_ns(), 42, False, [], 0]).encode()
    stream = iter([msg, b""])
    monkeypatch.setattr(
        Review, "step", lambda *args: dict(source="none", memory=False, extra_red=True)
    )
    run(
        NS(send=lambda _: None, recv=lambda n: next(stream)),
        bytearray(SIZE),
        sm,
        lambda name, **data: events.append(data),
    )
    assert events[0]["extra_red_frames"] == [42]
    assert events[0]["latest"] == dict(source="none", memory=False, extra_red=True)
    assert events[0]["diagnostic_only"]
