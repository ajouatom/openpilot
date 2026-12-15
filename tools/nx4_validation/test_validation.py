import unittest
import gzip
import json
from hashlib import sha256
from math import isclose
from pathlib import Path
from tempfile import TemporaryDirectory

from decisions import (NO_EXTERNAL_GUIDANCE, assess_video, decision_trace, external,
                       label_metrics, map_trace, video_evidence, visible_candidate)
from replay_data import SECOND, SOURCE_FIELDS, Timeline, Travel, read, write_csv
from routes import CURVE_AGE, TURN_AGE, Routes, class3_runs, profile_evidence, stub_trace
from speed import cap_windows, theoretical_cap
from validate import observed_expirations, paired_passages, run


def frame(now, payload):
    return {"mono_ns": now, "segment": "1", "kst": "synthetic", "hex": payload}


def segment(now, path=8, route=1, offset=200):
    return frame(now, (offset | path << 13 | route << 22).to_bytes(8, "little").hex())


def motion(now, speed=10, valid=True):
    return {"mono_ns": now, "seg": "1", "carState.vEgo": speed, "carState.valid": valid,
            "livePose.yaw_deg_s": -3, "livePose.yaw_pose_valid": True}


def candidate(now):
    return {
        "mono_ns": now, "file": "synthetic--1/rlog.zst", "carState.valid": 1, "carState.age": 0.01,
        "carState.status": 2, "carState.startMonoTime": SECOND // 2, "carState.turnMonoTime": SECOND,
        "carState.turnSide": 2, "carState.cityTurn": False, "carState.turnDistance": 100,
        "carState.vehicleNaviCurveRouteState": 1, "carState.vehicleNaviCurveRouteActive": True,
        "carState.vehicleNaviCurveRoadAllowed": True, "carState.vehicleNaviFrwInfo": 3,
        "carState.vehicleNaviJunctionType": 1, "carState.vehicleNaviJunctionSide": 2,
        "carrotMan.valid": 1, "carrotMan.age": 0.01,
        "carrotMan.externalRouteActive": False, "carrotMan.nGoPosDist": 0, "carrotMan.nGoPosTime": 0,
        "navRoute.valid": True, "navRoute.age": 0, "navRoute.points": 0,
        "navInstructionCarrot.valid": True, "navInstructionCarrot.age": 0,
        "navInstructionCarrot.maneuverType": "none", "navInstructionCarrot.maneuverDistance": 0,
        "navInstructionCarrot.distanceRemaining": 0, "mapRenderState.valid": 1,
    }


def label(**overrides):
    return dict({
        "site_id": "site", "approach_id": "approach", "evidence_ref": "local-video-at-frame",
        "method": "video_only", "nav_inputs": False, "nav_invariant": True,
        "start_mono_ns": SECOND, "end_mono_ns": 3 * SECOND, "clear": True, "continuous": True,
        "branch_id": "right-exit", "direction": "right", "outcome": "exit", "lane_reachable": True,
        "actual_branch_id": "right-exit", "actual_outcome": "exit",
        "provenance": "verified", "evidence_sha256": "b" * 64,
    }, **overrides)


REF = {"site_id": "site", "approach_id": "approach", "branch_id": "right-exit",
       "evidence_ref": "local-nav-reference", "provenance": "verified", "evidence_sha256": "a" * 64}


class RouteTests(unittest.TestCase):
    def test_padding_does_not_refresh_either_clock_and_bounds_are_inclusive(self):
        routes = Routes(Timeline([segment(SECOND), frame(2 * SECOND, "ff" * 8)]))
        self.assertEqual(routes.frames[-1]["event"], "ff_padding")
        self.assertEqual(routes.state(SECOND + CURVE_AGE, CURVE_AGE)[0], "selected")
        self.assertEqual(routes.state(SECOND + CURVE_AGE + 1, CURVE_AGE)[0], "update_missing_expired")
        self.assertEqual(routes.state(SECOND + TURN_AGE, TURN_AGE)[0], "selected")
        self.assertEqual(routes.state(SECOND + TURN_AGE + 1, TURN_AGE)[0], "update_missing_expired")
        results = routes.expirations(60 * SECOND)
        self.assertEqual([row["ff_padding_before_expiry"] for row in results], [1, 1])

    def test_reset_and_invalid_are_observed_even_if_path_clock_is_fresh(self):
        routes = Routes(Timeline([segment(SECOND), segment(2 * SECOND, 0, 2),
                                  segment(3 * SECOND, 63), segment(4 * SECOND, offset=8191),
                                  segment(5 * SECOND)]))
        self.assertEqual(routes.state(2 * SECOND, TURN_AGE)[0], "reset_replan_candidate")
        self.assertEqual(routes.state(3 * SECOND, CURVE_AGE)[0], "invalid_state")
        self.assertEqual(routes.state(4 * SECOND, TURN_AGE)[0], "offset_sentinel")
        self.assertEqual(routes.state(4 * SECOND, CURVE_AGE)[0], "selected")
        self.assertEqual(routes.resets()[0]["interpretation"], "returned_within_10s")

    def test_signed_csv_age_is_reported_only_when_topic_time_is_in_window(self):
        now = 4 * SECOND
        expiry = {"mono_ns": now, "clock": "curve_route_2s"}
        recent = dict(candidate(now + SECOND // 10), **{
            "carState.age": -0.02, "carState.vehicleNaviCurveRouteState": 3,
        })
        later = dict(recent, mono_ns=now + SECOND // 2)
        result = list(observed_expirations([expiry], Timeline([recent, later]), str))[0]
        self.assertIsNone(result["first_state3_within_500ms_ns"])
        self.assertEqual(result["state3_car_state_topic_mono_ns"], now + 120_000_000)
        result = list(observed_expirations([expiry], Timeline([later]), str))[0]
        self.assertEqual(result["state3_evidence"], "unverified")

    def test_class3_can_coincide_with_curve_while_4dc_is_absent(self):
        now = SECOND
        rows = list(class3_runs(Timeline([frame(now, "1b" + "00" * 7)]), Timeline([]),
                                [{"id": "curve", "event": "curve_right", "start_mono_ns": now,
                                  "end_mono_ns": now + SECOND}], {1: True}))
        self.assertEqual(rows[0]["4dc_frames"], 0)
        self.assertEqual(rows[0]["frw_counts"], "3=1")
        self.assertEqual(rows[0]["road_type"], "unknown_requires_independent_evidence")

    def test_stale_position_and_a9_bit_clear_are_distinct(self):
        zero = SECOND
        now = 3 * SECOND
        a9 = (50 | 8 << 13 | 0xa9 << 24 | 64 << 40)
        stubs = Timeline([frame(now, a9.to_bytes(8, "little").hex()),
                          frame(now + 1, (a9 | 8 << 32).to_bytes(8, "little").hex())])
        rows = list(stub_trace(stubs, Routes(Timeline([segment(zero)])),
                               Timeline([frame(now, "00" * 8)]),
                               Timeline([frame(zero, "00" * 8)]), str))
        self.assertEqual([row["candidate_stage"] for row in rows],
                         ["a9_valid_bit_clear", "unknown_fresh_position"])
        self.assertEqual(rows[0]["candidate_conditions"], "a9_valid_bit_clear unknown_fresh_position")


class AlignmentTests(unittest.TestCase):
    def test_integration_interpolates_and_breaks_on_gap(self):
        track = Travel(Timeline([motion(0), motion(SECOND // 4), motion(SECOND // 2),
                                 motion(2 * SECOND), motion(9 * SECOND // 4, valid=False)]))
        self.assertEqual(track.arrival(SECOND // 8, 2.5), (3 * SECOND // 8, "estimated"))
        self.assertEqual(track.arrival(0, 6), (None, "motion_gap"))
        self.assertEqual(track.arrival(SECOND, 3), (None, "motion_unknown"))

    def test_profile_pairs_by_same_segment_and_offset_and_computes_yaw_at_arrival(self):
        now = SECOND
        track = Timeline(motion(t * SECOND // 4) for t in range(17))
        raw = 10 | 9 << 13 | 100 << 23 | 500 << 33 | 1 << 53
        stub = 10 | 8 << 13 | 1 << 21 | 0x49 << 24 | 8 << 32 | 8 << 40
        paired = frame(now + SECOND // 8, stub.to_bytes(8, "little").hex())
        other_segment = dict(paired, mono_ns=now, segment="2")
        result = list(profile_evidence(
            Timeline([frame(now, raw.to_bytes(8, "little").hex())]), Timeline([paired, other_segment]),
            Routes(Timeline([segment(now)])), Timeline([]), Travel(track), track, str,
        ))[0]
        self.assertTrue(result["path8_path9_2s"])
        self.assertEqual(result["same_offset_4bf_count_250ms"], 1)
        self.assertEqual(result["nearest_4bf_delta_ms"], 125)
        self.assertEqual(result["nearest_4bf_path"], 8)
        self.assertEqual(result["arrival_mono_ns"], 2 * SECOND)
        self.assertEqual(result["arrival_yaw_deg_s"], -3)
        self.assertLess(result["curvature_inv_m"], 0)

    def test_only_same_site_and_approach_produce_pair(self):
        good = label()
        other_approach = label(approach_id="parallel", actual_outcome="mainline")
        straight = label(actual_outcome="mainline", actual_branch_id="through")
        rows = list(paired_passages([good, other_approach, straight], []))
        self.assertEqual([row["paired"] for row in rows], [True, True, False])


class DecisionTests(unittest.TestCase):
    def test_visible_candidate_age_and_unavailable_curve_state(self):
        self.assertEqual(visible_candidate(candidate(2 * SECOND))[0], "visible_preconditions_met")
        self.assertEqual(visible_candidate(candidate(47 * SECOND))[0], "candidate_age_expired_45s")
        result = visible_candidate(dict(candidate(2 * SECOND), **{"carState.vehicleNaviCurveRouteState": 3}))
        self.assertEqual(result[0], "curve_route_unavailable_unknown_cause")

    def test_map_state_is_not_a_match_and_external_route_is_observed(self):
        now = 2 * SECOND
        row = dict(candidate(now), **{"carrotMan.externalRouteActive": True})
        trace = list(decision_trace(Timeline([row]), Timeline([{"mono_ns": now, "source": "vturn"}]),
                                    Routes(Timeline([])), str, {}))
        self.assertEqual(trace[0]["map_stage"], "unknown_no_stock_junction_result_in_export")
        self.assertEqual(trace[0]["external_stage"], "external_route_observed")
        verdict = list(video_evidence(trace, [label()], {(SECOND // 2, SECOND): REF}, str))
        self.assertEqual(verdict[0]["independent_replay_verdict"], "unverified")
        self.assertEqual(verdict[0]["verdict_reason"], "external_route_or_instruction")

    def test_map_audit_separates_publication_absence_from_sampled_key_and_distance(self):
        now = 2 * SECOND
        row = candidate(now)
        key = visible_candidate(row)[1]
        sample = {"routeStartMonoTime": key[0], "turnMonoTime": key[1], "side": key[2],
                  "cityTurn": key[3], "distance": 110, "stockDistance": 100}
        for audit, expected in (
            ({"mapRenderState": 0}, "unknown_no_map_publication_in_segment"),
            ({"mapRenderState": 1, "stockJunction_nonzero": 0},
             "unknown_map_published_no_nonzero_stock_junction_in_audit"),
            ({"stockJunction_sample": [(SECOND, sample)]}, "unknown_no_sampled_stock_junction_result_for_candidate"),
            ({"stockJunction_sample": [(now, sample)]}, "recorded_stock_junction_key_and_distance_match"),
            ({"stockJunction_sample": [(now, dict(sample, side=1))]}, "recorded_stock_junction_identity_mismatch"),
            ({"stockJunction_sample": [(now, dict(sample, distance=131))]}, "recorded_stock_junction_distance_gate"),
        ):
            with self.subTest(expected=expected):
                self.assertEqual(map_trace(row, key, "1", now, {"1": audit})["map_stage"], expected)

    def test_video_evidence_requires_independence_and_branch_identity(self):
        start = {"external_stage": NO_EXTERNAL_GUIDANCE, "direction": "right"}
        for owner in (None, "unknown_other_owner_inputs"):
            self.assertEqual(assess_video(dict(start, external_stage=owner), REF, [label()])[1],
                             "external_guidance_state_unverified")
        self.assertEqual(assess_video(start, REF, [])[0], "unverified")
        self.assertEqual(assess_video(start, {}, [label()])[0], "unverified")
        self.assertEqual(assess_video(start, REF, [label(nav_inputs=True)])[0], "unverified")
        self.assertEqual(assess_video(start, REF, [label(nav_invariant=False)])[2], "unverified")
        self.assertEqual(assess_video(start, REF, [label(method="manual_video")])[:3],
                         ("agree", "same_branch_direction_and_reachable_lane", "unverified"))
        self.assertEqual(assess_video(start, REF, [label(branch_id="other-right")])[0], "disagree")
        self.assertEqual(assess_video(start, REF, [label(lane_reachable=False)])[0], "unverified")
        self.assertEqual(assess_video(start, REF, [label()])[2], "agree")
        self.assertEqual(assess_video(start, REF, [label(video_sha256=REF["evidence_sha256"])])[0], "unverified")

    def test_expired_or_missing_nav_fields_do_not_prove_absence(self):
        now = 2 * SECOND
        row = candidate(now)
        self.assertEqual(external(row), NO_EXTERNAL_GUIDANCE)
        self.assertIsNone(external(row, now + SECOND))
        for field, value in (("navRoute.age", -0.01), ("navInstructionCarrot.maneuverType", None),
                             ("carrotMan.nGoPosDist", "")):
            self.assertIsNone(external(dict(row, **{field: value}), now + SECOND // 10))
        self.assertEqual(external(dict(row, **{"navRoute.points": 1})), "external_nav_route_points_observed")

    def test_false_agreement_uses_actual_passage_and_metrics_require_denominator(self):
        now = 2 * SECOND
        trace = list(decision_trace(Timeline([candidate(now)]), Timeline([]), Routes(Timeline([])), str, {}))
        straight = label(actual_outcome="mainline", actual_branch_id="mainline")
        verdicts = list(video_evidence(trace, [straight], {(SECOND // 2, SECOND): REF}, str))
        self.assertEqual(label_metrics([straight], verdicts)["false_agreement_count"], 1)
        self.assertIsNone(label_metrics([], [])["false_agreement_count"])
        self.assertIsNone(label_metrics([], [])["positive_miss_fraction"])


class SpeedTests(unittest.TestCase):
    def test_raw_envelope_has_target_speed_at_arrival_and_never_reduces_with_distance(self):
        self.assertTrue(isclose(theoretical_cap(0, -0.01), theoretical_cap(0, 0.01)))
        self.assertGreater(theoretical_cap(200, -0.01), theoretical_cap(0, -0.01))

    def test_virtual_cap_and_driver_intervention_remain_separate(self):
        now = 2 * SECOND
        control = dict(candidate(now), **{"longitudinalPlan.valid": "1", "longitudinalPlan.age": "0",
                                         "longitudinalPlan.cruiseTarget": 85, "carState.vCruise": 90,
                                         "carrotMan.vTurnSpeed": 80, "carState.speedBumpDistance": 25,
                                         "carrotMan.xSpdType": 4, "carrotMan.xSpdDist": 50})
        source = {"mono_ns": now, "source": "vturn", "current_curve_speed": 60,
                  "curve_distance": 50, "road_allowed": True, "route_state": "1"}
        sample = dict(motion(now), **{"carState.brakePressed": True, "carState.aEgo": -2})
        track = Timeline([sample])
        event = {"id": "decel", "event": "decel", "start_mono_ns": now, "end_mono_ns": now,
                 "start_seg": "1", "end_seg": "1", "peak_a_mps2": -2}
        row = list(cap_windows([event], Timeline([control]), Timeline([source]), track, [],
                               Travel(track), [], str))[0]
        self.assertEqual(row["logged_oem_virtual_first_cap_kph"], 60)
        self.assertEqual(row["vision_first_cap_kph"], 80)
        self.assertEqual(row["actual_decel_peak_mps2"], -2)
        self.assertEqual(row["window_brake"], "present")
        self.assertEqual(row["window_bump"], "present")
        self.assertEqual(row["window_camera_or_section"], "present")
        self.assertIsNone(row["mainline_virtual_cap_review"])


class ArchiveIntegrationTests(unittest.TestCase):
    def test_csv_and_gz_archive_preserve_provenance_freshness_conflicts_and_expiry(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "can").mkdir()
            (root / "motion").mkdir()
            (root / "can/summary.json").write_text(json.dumps({
                "coverage": {"segments": 1, "wall_minus_mono_ns": 0}, "bus0": {},
            }), encoding="utf-8")
            write_csv(root / "can/bus0_can.csv", [
                dict(segment(SECOND), stream="can", src=0, id="0x4B9"),
                dict(frame(SECOND, "09" + "00" * 7), stream="can", src=0, id="0x4A3"),
            ])
            (root / "can/bus0_can.csv.gz").write_bytes(gzip.compress((root / "can/bus0_can.csv").read_bytes()))
            write_csv(root / "can/turn_arrival_candidates.csv", [], ["branch"])
            write_csv(root / "motion/segments_kst.csv", [{"seg": 1, "fcamera_in_tar": 1}])
            for name in ("geometry_kst", "decelerations_kst"):
                write_csv(root / f"motion/{name}.csv", [], ["id"])
            write_csv(root / "motion/samples_10hz.csv", [motion(2 * SECOND), motion(47 * SECOND)])
            write_csv(root / "control.csv", [
                candidate(2 * SECOND),
                dict(candidate(3 * SECOND), **{"carState.turnMonoTime": 2 * SECOND, "navRoute.age": 1}),
                dict(candidate(5 * SECOND), **{"carState.turnMonoTime": 4 * SECOND}),
                dict(candidate(6 * SECOND), **{"carState.turnMonoTime": 4 * SECOND}),
                dict(candidate(8 * SECOND), **{"carState.turnMonoTime": 7 * SECOND}),
                dict(candidate(10 * SECOND), **{"carState.turnMonoTime": 9 * SECOND}),
                candidate(47 * SECOND),
            ])
            (root / "sources.tsv").write_text("\t".join(
                {"seg": "1", "mono_ns": str(2 * SECOND), "source": "hda_ramp", "speed": "140",
                 "route_state": "1"}.get(field, "") for field in SOURCE_FIELDS) + "\n", encoding="utf-8")
            video = root / "video.hevc"
            video.write_bytes(b"synthetic raw camera fixture")
            video_hash = sha256(video.read_bytes()).hexdigest()
            oem = root / "oem.txt"
            oem.write_bytes(b"synthetic independent OEM branch survey")
            refs = root / "references.csv"
            write_csv(refs, [
                dict(REF, session=SECOND // 2, candidate_mono_ns=stamp * SECOND,
                     evidence_source="oem_branch_survey", evidence_path=oem.name,
                     evidence_sha256=sha256(oem.read_bytes()).hexdigest())
                for stamp in (1, 2, 4, 7, 9)
            ])

            def replay_label(at, *, logged_model=False, **overrides):
                row = label(start_mono_ns=at * SECOND, end_mono_ns=at * SECOND, **overrides)
                decision = {key: row[key] for key in ("branch_id", "direction", "outcome", "lane_reachable")}
                sample = {"video_sha256": video_hash, "start_mono_ns": row["start_mono_ns"],
                          "end_mono_ns": row["end_mono_ns"], "initial_state_sha256": "c" * 64,
                          "decision": decision}
                path = root / f"replay-{at}.json"
                path.write_text(json.dumps({
                    "input_source": "raw_road_camera", "logged_model_used": logged_model,
                    "nav_off": dict(sample, nav_inputs=False), "nav_changed": dict(sample, nav_inputs=True),
                }), encoding="utf-8")
                return dict(row, evidence_source="raw_road_camera_replay", evidence_path=path.name,
                            evidence_sha256=sha256(path.read_bytes()).hexdigest(),
                            video_path=video.name, video_sha256=video_hash)

            labels = root / "labels.csv"
            write_csv(labels, [
                replay_label(2),
                replay_label(3),
                replay_label(5),
                replay_label(6, branch_id="other-right"),
                replay_label(8, logged_model=True),
                dict(replay_label(10), evidence_sha256=""),
            ])
            output = run(root, set(), labels, refs)
            report = json.loads((output / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(report["replayed_export_segments"], 1)
            self.assertEqual(report["21_route_expiry_events"], {"curve_route_2s": 1, "selected_path_45s": 1})
            self.assertEqual(report["24_speed_selections"], {"hda_ramp": 1})
            rows = list(read(output, "26-7-video.csv"))
            self.assertEqual([row["verdict_reason"] for row in rows], [
                "same_branch_direction_and_reachable_lane",
                "external_guidance_state_unverified",
                "conflicting_labels_during_candidate",
                "video_source_hash_or_independent_reference_unverified",
                "video_source_hash_or_independent_reference_unverified",
            ])
            self.assertEqual([row["independent_replay_verdict"] for row in rows], ["agree"] + ["unverified"] * 4)
            self.assertEqual(rows[0]["last_observed_mono_ns"], str(2 * SECOND))
            self.assertEqual(report["26-7"]["positive_windows_with_sufficient_observation"], 1)
            self.assertEqual(report["26-7"]["positive_miss_fraction"], 0)
            self.assertEqual(report["26-7"]["false_agreement_count"], 0)


if __name__ == "__main__":
    unittest.main()
