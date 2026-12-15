"""Run NX4 checks 21–25 and 26-7 against local archive exports."""

import argparse
import json
from collections import Counter, defaultdict
from functools import partial
from pathlib import Path

from decisions import (HDA_CURVE, STOCK, candidate_conditions, checked_labels, checked_references,
                       decision_sample, decision_trace, fresh, label_metrics, video_evidence)
from evidence import uncontested_labels
from replay_data import SECOND, Timeline, Travel, archive_time, flag, integer, number, read, timestamp, write_csv
from report import report
from routes import Routes, class3_runs, profile_evidence, road_code, stub_trace, turn_clocks
from speed import cap_windows

CAN_STREAMS = ("0x4A3", "0x4B4", "0x4B9", "0x4BF", "0x4DC", "0x4B0", "0x2A3")
PASSAGE_COLUMNS = (
    "site_id approach_id outcome actual_branch_id paired start_mono_ns end_mono_ns method evidence_ref "
    "associated_4dc_arrival_frames path8_path9_at_rx_2s same_sign_yaw_ge_1deg_s "
    "opposite_sign_yaw_ge_1deg_s rx_first_mono_ns"
).split()


def selected_speeds(sources, control, routes, kst, map_audit):
    for row in sources.rows:
        if row["source"] not in STOCK | HDA_CURVE:
            continue
        now = timestamp(row)
        plan = control.before(now, SECOND // 4)
        key, checks = candidate_conditions(plan, now)
        trace = decision_sample(plan, row, routes, kst, now, key, checks, map_audit)
        curve_plan = plan if fresh(plan, "carState", limit=0.25, at_ns=now) else {}
        yield dict(trace, **{
            "segment": row["seg"], "source": row["source"], "ego_kph": number(row, "ego"),
            "gas": flag(row, "gas"), "brake": flag(row, "brake"), "route_state": row["route_state"],
            "plan_mono_ns": plan.get("mono_ns"), "source_junction_type": integer(row, "junction_type"),
            "source_junction_side": integer(row, "junction_side"),
            "source_ramp": flag(row, "ramp"), "source_curve_road_allowed": flag(row, "road_allowed"),
            "source_curve_distance_m": number(row, "curve_distance"),
            "source_curve_target_kph": number(row, "curve_speed"),
            "source_curve_current_kph": number(row, "current_curve_speed"),
            "nearby_car_state_curve_route_active": flag(curve_plan, "carState.vehicleNaviCurveRouteActive"),
            "nearby_car_state_curve_curvature_inv_m": number(curve_plan, "carState.vehicleNaviCurveCurvature"),
            "map_match_dependency": "stock_candidate_uses_stock_junction" if row["source"] in STOCK
            else "hda_curve_candidate_independent_of_stock_junction",
            "selection_basis": "logged_winner_other_scores_unavailable",
        })


def paired_passages(labels, profiles):
    sites = defaultdict(list)
    for label in labels:
        if (label["actual_outcome"] in {"exit", "mainline"} and flag(label, "nav_inputs") is False
                and flag(label, "clear") is True and flag(label, "continuous") is True):
            sites[label["site_id"], label["approach_id"]].append(label)
    arrivals = Timeline(dict(row, rx_mono_ns=row["mono_ns"], mono_ns=row["arrival_mono_ns"])
                        for row in profiles if row["arrival_mono_ns"] is not None)
    for (site, approach), group in sites.items():
        paired = {row["actual_outcome"] for row in group} == {"exit", "mainline"}
        for label in group:
            hits = arrivals.window(label["start_mono_ns"], label["end_mono_ns"])
            signs = Counter("same_sign" if row["curvature_inv_m"] * row["arrival_yaw_over_v_inv_m"] > 0
                            else "opposite_sign" for row in hits
                            if row["arrival_yaw_over_v_inv_m"] is not None
                            and abs(row["arrival_yaw_deg_s"]) >= 1)
            yield {
                "site_id": site, "approach_id": approach, "outcome": label["actual_outcome"],
                "actual_branch_id": label["actual_branch_id"], "paired": paired,
                "start_mono_ns": label["start_mono_ns"], "end_mono_ns": label["end_mono_ns"],
                "method": label["method"], "evidence_ref": label["evidence_ref"],
                "associated_4dc_arrival_frames": len(hits),
                "path8_path9_at_rx_2s": sum(row["path8_path9_2s"] for row in hits),
                "same_sign_yaw_ge_1deg_s": signs["same_sign"],
                "opposite_sign_yaw_ge_1deg_s": signs["opposite_sign"],
                "rx_first_mono_ns": min((row["rx_mono_ns"] for row in hits), default=None),
            }


def observed_expirations(expirations, control, kst):
    for row in expirations:
        now = timestamp(row)
        record = dict(row, kst=kst(now))
        if row["clock"] == "curve_route_2s":
            nearby = [sample for sample in control.window(now, now + SECOND // 2)
                      if flag(sample, "carState.valid") is True
                      and integer(sample, "carState.vehicleNaviCurveRouteState") == 3]
            strict = next((sample for sample in nearby if fresh(sample, "carState")), {})
            signed = next((sample for sample in nearby
                           if (age := number(sample, "carState.age")) is not None and age < 0
                           and now <= timestamp(sample) - round(age * SECOND) <= now + SECOND // 2), {})
            evidence = strict or signed
            record.update(
                first_state3_within_500ms_ns=timestamp(strict) if strict else None,
                first_state3_within_500ms_signed_age_ns=timestamp(signed) if signed else None,
                state3_car_state_topic_mono_ns=timestamp(evidence) - round(number(evidence, "carState.age") * SECOND)
                if evidence else None,
                state3_car_state_age_s=number(evidence, "carState.age"),
                state3_evidence="nonnegative_topic_age" if strict else
                "negative_export_age_topic_time_within_window" if signed else "unverified",
            )
        yield record


def summary_stats(can, source, archive, outputs, labels, control, coverage):
    profiles = outputs["23-4dc-arrivals"]
    speed_rows = outputs["25-virtual-comparison"]
    verdicts = outputs["26-7-video"]
    archive_ids = archive["bus0"]
    gaps = [row for row in outputs["21-selected-burst-gaps"] if row["window"] == "between_selected_bursts"]
    selections = outputs["25-stock-selections"]
    curve_expiries = [row for row in outputs["21-route-expiries"] if row["clock"] == "curve_route_2s"]
    return {
        "rlog_segments_from_extraction": archive["coverage"]["segments"],
        "replayed_export_segments": len(coverage),
        "replayed_segment_ids": [row["segment"] for row in coverage],
        "sources_tsv_rows": len(source.rows),
        "bus0_frames": {msg: len(can[msg].rows) for msg in CAN_STREAMS},
        "4b0_2a3_all_log_extraction": {
            msg: archive_ids.get(msg, {}).get("all_log_stream_src_payload_bytes_count")
            for msg in ("0x4B0", "0x2A3")
        },
        "21_route_frame_events": dict(Counter(row["event"] for row in outputs["21-route-frames"])),
        "21_route_expiry_events": dict(Counter(row["clock"] for row in outputs["21-route-expiries"])),
        "21_curve_expiries_with_state3_within_500ms": sum(
            row["first_state3_within_500ms_ns"] is not None for row in curve_expiries),
        "21_curve_expiry_state3_evidence": dict(Counter(row["state3_evidence"] for row in curve_expiries)),
        "21_selected_burst_gaps": {"windows": len(gaps), "over_2s": sum(row["over_2s"] for row in gaps),
                                   "over_45s": sum(row["over_45s"] for row in gaps)},
        "21_terminal_45s_expiries": sum(bool(row["actual_selection_expiry_mono_ns"])
            for row in outputs["21-selected-burst-gaps"] if row["window"] != "between_selected_bursts"),
        "22_link_class_frames": dict(Counter(road_code(row)[0] for row in can["0x4A3"].rows)),
        "22_class3_runs": len(outputs["22-class3-runs"]),
        "23_non_padding_profiles": len(profiles),
        "23_path_profile_counts": dict(Counter(f'{row["path"]}/{row["profile_type"]}' for row in profiles)),
        "23_path8_path9_frames_2s": sum(row["path8_path9_2s"] for row in profiles),
        "23_path8_path9_frames_45s": sum(row["selected_path_45s"] == 8 and row["path"] == 9 for row in profiles),
        "23_4bf_same_offset_frames": sum(row["same_offset_4bf_count_250ms"] > 0 for row in profiles),
        "23_arrivals": dict(Counter(row["arrival_alignment"] for row in profiles)),
        "23_matched_sites": len({(row["site_id"], row["approach_id"])
                                 for row in outputs["23-paired-passages"] if row["paired"]}),
        "24_raw_4bf_gate": dict(Counter(row["candidate_stage"] for row in outputs["24-stock-candidate-frames"])),
        "24_display_precheck": dict(Counter(row["precheck"] for row in outputs["24-decision-trace"])),
        "24_display_precheck_conditions": dict(Counter(
            condition for row in outputs["24-decision-trace"] for condition in row["precheck_conditions"].split())),
        "24_speed_selections": dict(Counter(row["source"] for row in selections)),
        "24_selection_trace_by_segment": dict(Counter(row["segment"] for row in selections)),
        "24_selection_map_stages": dict(Counter(row["map_stage"] for row in selections)),
        "24_observed_map_evidence_stages": dict(Counter(row["map_stage"] for row in outputs["24-decision-trace"])),
        "25_selections_above_latest_cruise_target": sum(
            (row["desired_minus_cruise_kph"] or 0) > 0 for row in outputs["25-stock-selections"]),
        "25_windows": dict(Counter(row["event"] for row in speed_rows)),
        "25_virtual_mainline_review_windows": sum(row["mainline_virtual_cap_review"] is True for row in speed_rows)
        if any(row["video_passage"] == "mainline" for row in speed_rows) else None,
        "25_labelled_exit_curve_windows_without_prior_virtual_cap": sum(
            row["exit_window_without_preceding_virtual_cap"] is True for row in speed_rows)
        if any(row["exit_window_without_preceding_virtual_cap"] is not None for row in speed_rows) else None,
        "26-7_labels": len(labels),
        "26-7_offline_label_counts": dict(Counter(row["offline_label_verdict"] for row in verdicts)),
        "26-7_label_provenance": dict(Counter(row["provenance"] for row in labels)),
        "26-7_verdict_reasons": dict(Counter(row["verdict_reason"] for row in verdicts)),
        "26-7": label_metrics(labels, verdicts, control),
    }


def map_audit_data(root):
    path = root / "validation26/rlog_audit_summary.json"
    if not path.is_file():
        return {}
    audit = json.loads(path.read_text(encoding="utf-8-sig"))
    return {str(entry["seg"]): entry["stats"] for entry in audit.get("per_segment_1214", ())}


def run(root, focus, labels_path=None, references_path=None, output_name="offline26-revised"):
    archive = json.loads((root / "can/summary.json").read_text(encoding="utf-8-sig"))
    kst = partial(archive_time, archive["coverage"]["wall_minus_mono_ns"])
    labels = checked_labels(read(labels_path.parent, labels_path.name), labels_path.parent) if labels_path else []
    refs = (checked_references(read(references_path.parent, references_path.name), references_path.parent)
            if references_path else {})
    independent_labels = uncontested_labels(labels)
    all_can = defaultdict(list)
    for row in read(root, "can/bus0_can.csv.gz"):
        if row["stream"] == "can" and row["src"] == "0" and row["id"] in CAN_STREAMS:
            all_can[row["id"]].append(row)
    can = {msg: Timeline(all_can[msg]) for msg in CAN_STREAMS}
    roads = Timeline(row for row in can["0x4A3"].rows if len(row["hex"]) == 16)
    positions = Timeline(row for row in can["0x4B4"].rows if len(row["hex"]) == 16)
    routes = Routes(can["0x4B9"])
    motion = Timeline(read(root, "motion/samples_10hz.csv"))
    travel = Travel(motion)
    control = Timeline(read(root, "control.csv"))
    sources = Timeline(read(root, "sources.tsv"))
    if not all((roads.rows, routes.frames, motion.rows, control.rows, sources.rows)):
        raise ValueError("Archive is missing usable CAN, motion, control, or source data.")
    geometry = list(read(root, "motion/geometry_kst.csv"))
    decels = list(read(root, "motion/decelerations_kst.csv"))
    segments = {int(row["seg"]): flag(row, "fcamera_in_tar")
                for row in read(root, "motion/segments_kst.csv")}
    source_counts = Counter(int(row["seg"]) for row in sources.rows)
    control_counts = Counter(int(row["file"].split("/")[0].rsplit("--", 1)[-1]) for row in control.rows)
    motion_counts = Counter(int(row["seg"]) for row in motion.rows)
    coverage = [{"segment": seg, "control_rows": control_counts[seg],
                 "motion_rows": motion_counts[seg], "source_rows": source_counts[seg], "fcamera_in_tar": camera}
                for seg, camera in sorted(segments.items())]
    map_audit = map_audit_data(root)
    point_log = root / "vnavi26-v0/point_lifetime.csv"
    route_paths = {row["file"].split("/")[0].rsplit("--", 1)[0] for row in control.rows}
    lifetime_routes = {f"{root.name}/{route}" for route in route_paths}
    lifetime = (row for row in read(point_log.parent, point_log.name)
                if row["route"] in lifetime_routes) if point_log.is_file() else ()
    profiles = list(profile_evidence(can["0x4DC"], can["0x4BF"], routes, roads, travel, motion, kst))
    raw = list(stub_trace(can["0x4BF"], routes, roads, positions, kst))
    trace = list(decision_trace(control, sources, routes, kst, map_audit))
    end_ns = max(timeline.times[-1] for timeline in (*can.values(), motion, control, sources) if timeline.rows)
    expirations = routes.expirations(end_ns)
    outputs = {
        "21-route-frames": routes.frames,
        "21-route-expiries": list(observed_expirations(expirations, control, kst)),
        "21-selected-burst-gaps": list(routes.selected_burst_gaps(end_ns, expirations)),
        "21-route-resets": routes.resets(),
        "21-turn-clocks": list(turn_clocks(read(root, "can/turn_arrival_candidates.csv"),
                                            routes, Timeline(raw), roads, positions, travel, control, kst, lifetime)),
        "22-class3-runs": list(class3_runs(roads, can["0x4DC"], geometry, segments)),
        "23-4dc-arrivals": profiles,
        "23-paired-passages": list(paired_passages(independent_labels, profiles)),
        "24-stock-candidate-frames": raw,
        "24-decision-trace": trace,
        "25-stock-selections": list(selected_speeds(sources, control, routes, kst, map_audit)),
        "25-virtual-comparison": list(cap_windows(decels + geometry, control, sources, motion, profiles,
                                                   travel, independent_labels, kst)),
        "26-7-video": list(video_evidence(trace, labels, refs, kst)),
    }
    replayed = [row for row in coverage if all(row[key] for key in ("control_rows", "motion_rows", "source_rows"))]
    outputs["replay-segments"] = coverage
    summary = summary_stats(can, sources, archive, outputs, labels, control, replayed)
    destination = root / output_name
    destination.mkdir(exist_ok=True)
    for name, rows in outputs.items():
        write_csv(destination / f"{name}.csv", rows, PASSAGE_COLUMNS if name == "23-paired-passages" else None)
    (destination / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
                                              encoding="utf-8")
    (destination / "report-ko.md").write_text(report(summary, outputs, focus), encoding="utf-8")
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path, help="Archive directory.")
    parser.add_argument("--output-name", default="offline26-revised", help="Output subdirectory in the archive")
    parser.add_argument("--labels", type=Path, help="Independent video evidence CSV")
    parser.add_argument("--branch-references", type=Path, help="OEM session/candidate to verified branch CSV")
    parser.add_argument("--focus-segments", nargs="+", type=int, default=[])
    args = parser.parse_args()
    try:
        print(run(args.archive.resolve(), set(args.focus_segments), args.labels, args.branch_references))
    except (KeyError, OSError, ValueError) as error:
        parser.exit(2, f"NX4 validation: {error}\n")


if __name__ == "__main__":
    main()
