"""Observed decision stages and independent video evaluation."""

from collections import Counter, defaultdict
from pathlib import Path

from evidence import label_claim, label_provenance, reference_provenance, uncontested_labels
from replay_data import SECOND, flag, integer, number, timestamp
from routes import CURVE_AGE

STOCK = {"stock_turn", "stock_ramp"}
HDA_CURVE = {"hda_curve", "hda_ramp"}
APPROACH_OUTCOMES = {"exit", "mainline", "merge", "turn", "unknown"}
NO_EXTERNAL_GUIDANCE = "no_external_guidance_in_fresh_observed_inputs"
UNKNOWN_EXTERNAL_GUIDANCE = "unknown_other_owner_inputs"
INACTIVE_MANEUVERS = {"", "invalid", "none"}


def fresh(row, topic, limit=1.0, at_ns=None):
    age = number(row, topic + ".age")
    if flag(row, topic + ".valid") is not True or age is None or age < 0:
        return False
    if at_ns is not None:
        if at_ns < timestamp(row):
            return False
        age += (at_ns - timestamp(row)) / SECOND
    return age < limit


def external(row, now=None):
    carrot_fresh = fresh(row, "carrotMan", at_ns=now)
    instruction_fresh = fresh(row, "navInstructionCarrot", at_ns=now)
    route_fresh = fresh(row, "navRoute", at_ns=now)
    route = flag(row, "carrotMan.externalRouteActive")
    values = [number(row, key) for key in ("carrotMan.nGoPosDist", "carrotMan.nGoPosTime")]
    route_lengths = [number(row, key) for key in (
        "navInstructionCarrot.distanceRemaining", "navInstructionCarrot.maneuverDistance")]
    maneuver = row.get("navInstructionCarrot.maneuverType")
    maneuver = maneuver.strip().lower() if isinstance(maneuver, str) else None
    points = integer(row, "navRoute.points")
    if carrot_fresh and (route is True or any(x is not None and x > 0 for x in values)):
        return "external_route_observed"
    if route_fresh and points is not None and points > 0:
        return "external_nav_route_points_observed"
    if instruction_fresh and ((maneuver is not None and maneuver not in INACTIVE_MANEUVERS)
                              or any(x is not None and x > 0 for x in route_lengths)):
        return "active_nav_instruction_observed"
    if (carrot_fresh and route is False and values == [0, 0] and instruction_fresh
            and maneuver in INACTIVE_MANEUVERS and route_lengths == [0, 0] and route_fresh and points == 0):
        return NO_EXTERNAL_GUIDANCE
    return None


def candidate_conditions(row, now):
    session = integer(row, "carState.startMonoTime")
    stamp = integer(row, "carState.turnMonoTime")
    side = integer(row, "carState.turnSide")
    city = flag(row, "carState.cityTurn")
    distance = number(row, "carState.turnDistance")
    status = integer(row, "carState.status")
    route_state = integer(row, "carState.vehicleNaviCurveRouteState")
    active = flag(row, "carState.vehicleNaviCurveRouteActive")
    allowed = flag(row, "carState.vehicleNaviCurveRoadAllowed")
    frw = integer(row, "carState.vehicleNaviFrwInfo")
    junction_type = integer(row, "carState.vehicleNaviJunctionType")
    junction_side = integer(row, "carState.vehicleNaviJunctionSide")
    map_side = integer(row, "carState.vehicleNaviMapTurnSide")
    car_fresh = fresh(row, "carState", at_ns=now)
    valid_key = session is not None and stamp is not None and 0 < session < stamp and side in (1, 2) and city is not None
    key = (session, stamp, side, city) if car_fresh and valid_key and stamp <= now else None
    if not car_fresh:
        return key, {"car_state": "unknown_car_state"}
    checks = {
        "display_route": "pass" if status == 2 else "unknown_display_route" if status is None else "display_route_not_active",
        "candidate_identity": "pass" if valid_key else "missing_or_invalid_candidate_fields",
        "age": "unknown_candidate_stamp" if not valid_key else "unknown_future_stamp" if now < stamp else
        "candidate_age_expired_45s" if now - stamp > 45 * SECOND else "pass",
        "distance": "unknown_distance" if distance is None else "pass" if 1 <= distance <= 225 else "outside_publish_distance",
    }
    if city is True:
        checks["city_side"] = ("unknown_city_side" if not valid_key or map_side is None else
                               "pass" if map_side == side else "city_turn_side_not_confirmed")
    if city is False or not valid_key:
        # Log each curve/ramp gate even if another gate already failed.
        checks.update(
            curve_route="curve_route_unavailable_unknown_cause" if route_state == 3 else
            "unknown_curve_route" if route_state is None or active is None else
            "pass" if active and route_state == 1 else "curve_route_not_active",
            curve_road="unknown_road_allowed" if allowed is None else "pass" if allowed else "curve_road_excluded",
            frw="unknown_frw" if frw is None else "pass" if frw in (1, 2, 3, 4) else "frw_outside_1_to_4",
            junction_type="unknown_junction_type" if junction_type is None else
            "pass" if junction_type == 1 else "junction_not_exit",
            junction_side="unknown_candidate_or_junction_side" if not valid_key or junction_side is None else
            "pass" if junction_side == side else "exit_side_not_confirmed",
        )
    return key, checks


def visible_candidate(row):
    key, checks = candidate_conditions(row, timestamp(row))
    return next((check for check in checks.values() if check != "pass"), "visible_preconditions_met"), key


def map_trace(row, key, segment, now, map_audit):
    audit = map_audit.get(segment)
    result = {"map_publications_in_segment": audit.get("mapRenderState") if audit else None,
              "map_nonzero_stock_junction_in_segment": audit.get("stockJunction_nonzero") if audit else None,
              "map_evidence_source": "validation26/rlog_audit_summary.json" if audit else None}
    stage = "unknown_no_stock_junction_result_in_export"
    if audit and result["map_publications_in_segment"] == 0:
        stage = "unknown_no_map_publication_in_segment"
    elif audit and result["map_nonzero_stock_junction_in_segment"] == 0:
        stage = "unknown_map_published_no_nonzero_stock_junction_in_audit"
    elif audit:
        stage = "unknown_no_sampled_stock_junction_result_for_candidate"
        samples = [(int(at), sample) for at, sample in audit.get("stockJunction_sample", ())
                   if key and key[1] <= int(at) <= now and now - int(at) <= 800_000_000]
        if samples:
            at, sample = max(samples, key=lambda item: item[0])
            sample_key = (sample.get("routeStartMonoTime"), sample.get("turnMonoTime"),
                          sample.get("side"), sample.get("cityTurn"))
            result.update(map_evidence_mono_ns=at, map_evidence_age_s=(now - at) / SECOND,
                          map_distance_m=sample.get("distance"),
                          map_stock_distance_m=sample.get("stockDistance"))
            offset = number(sample, "distance"), number(sample, "stockDistance")
            distance = number(row, "carState.turnDistance")
            if key != sample_key:
                stage = "recorded_stock_junction_identity_mismatch"
            elif None in (*offset, distance):
                stage = "unknown_recorded_stock_junction_distance"
            elif abs(offset[0] - offset[1]) > 30 or distance + offset[0] - offset[1] < 1:
                stage = "recorded_stock_junction_distance_gate"
            else:
                stage = "recorded_stock_junction_key_and_distance_match"
    return dict(result, map_stage=stage)


def decision_trace(control, sources, routes, kst, map_audit):
    for row in control.rows:
        now = timestamp(row)
        source = sources.before(now, SECOND // 4)
        key, checks = candidate_conditions(row, now)
        if key is None and source.get("source") not in STOCK | HDA_CURVE:
            continue
        yield decision_sample(row, source, routes, kst, now, key, checks, map_audit)


def decision_sample(row, source, routes, kst, now, key, checks, map_audit):
    owner = external(row, now)
    speed_source = source.get("source")
    direction = ("left" if key[2] == 1 else "right") if key else None
    opposite = {"left": "right", "right": "left"}.get(direction)
    same_signal = flag(row, f"carState.{direction}Blinker") if key else None
    reverse_signal = flag(row, f"carState.{opposite}Blinker") if key else None
    gas, brake, long_active = (flag(source, key) for key in ("gas", "brake", "long_active"))
    if gas is None and fresh(row, "carState", at_ns=now):
        gas = flag(row, "carState.gasPressed")
    driver_conditions = [
        name for name, value in (("observed_opposite_blinker", reverse_signal),
                                 ("observed_gas", gas), ("observed_brake", brake),
                                 ("observed_long_inactive", long_active is False)) if value is True
    ]
    if key and not key[3] and same_signal is not True:
        driver_conditions.append("ramp_same_side_driver_or_atc_signal_unconfirmed")
    driver_conditions.append("unknown_exact_can_gear_and_atc_inputs")
    desired = number(source, "speed")
    target = number(row, "longitudinalPlan.cruiseTarget") if fresh(row, "longitudinalPlan", at_ns=now) else None
    route_state, last_4b9 = routes.state(now, CURVE_AGE)
    segment = row["file"].split("/")[0].rsplit("--", 1)[-1] if row.get("file") else source.get("seg")
    failures = [check for check in checks.values() if check != "pass"]
    return {
        "mono_ns": now, "kst": kst(now), "file_seg": segment, "control_mono_ns": row.get("mono_ns"),
        "session": key[0] if key else None, "candidate_mono_ns": key[1] if key else None,
        "direction": direction, "city_turn": key[3] if key else None,
        "precheck": failures[0] if failures else "visible_preconditions_met",
        "precheck_conditions": " ".join(failures),
        **{f"gate_{name}": check for name, check in checks.items()},
        "external_stage": owner or UNKNOWN_EXTERNAL_GUIDANCE,
        "driver_stage": " ".join(driver_conditions),
        "driver_same_side_blinker": same_signal, "driver_opposite_blinker": reverse_signal,
        "driver_gas": gas, "driver_brake": brake, "long_active": long_active,
        "carrot_atc_type": row.get("carrotMan.atcType") if fresh(row, "carrotMan", at_ns=now) else None,
        "raw_4b9_stage": route_state, "latest_4b9_mono_ns": last_4b9.get("mono_ns"),
        "observed_curve_route_state": integer(row, "carState.vehicleNaviCurveRouteState"),
        "observed_exit_side": integer(row, "carState.vehicleNaviJunctionSide"),
        "observed_curve_is_ramp": flag(row, "carState.vehicleNaviCurveIsRamp"),
        **map_trace(row, key, segment, now, map_audit),
        "map_render_valid": flag(row, "mapRenderState.valid"),
        "map_render_age_s": number(row, "mapRenderState.age"),
        "speed_stage": "stock_selected" if speed_source in STOCK else
        "hda_curve_selected" if speed_source in HDA_CURVE else
        "other_source_selected_reason_unknown" if speed_source else "unknown_no_fresh_speed_source",
        "speed_source": speed_source, "source_mono_ns": source.get("mono_ns"),
        "desired_kph": desired, "cruise_target_kph": target,
        "desired_minus_cruise_kph": round(desired - target, 3)
        if desired is not None and target is not None else None,
    }


def checked_labels(rows, base=Path(".")):
    labels = list(rows)
    for row in labels:
        start, end = integer(row, "start_mono_ns"), integer(row, "end_mono_ns")
        if not (start is not None and end is not None and 0 <= start <= end
                and row.get("site_id") and row.get("approach_id")
                and row.get("outcome") in APPROACH_OUTCOMES
                and row.get("actual_outcome") in APPROACH_OUTCOMES
                and (row["actual_outcome"] == "unknown" or row.get("actual_branch_id"))
                and row.get("direction") in {"left", "right", "straight", "unknown"}
                and row.get("method") in {"manual_video", "video_only"}):
            raise ValueError("Invalid video label. See the input schema in README.md.")
        row["start_mono_ns"], row["end_mono_ns"] = start, end
        row["provenance"] = label_provenance(row, base) if row.get("evidence_ref") else "unverified"
    return labels


def checked_references(rows, base=Path(".")):
    refs = {}
    for row in rows:
        key = integer(row, "session"), integer(row, "candidate_mono_ns")
        if not (key[0] is not None and key[1] is not None and 0 < key[0] < key[1]):
            raise ValueError("Invalid OEM branch reference clock. See README.md.")
        identified = all(row.get(field) for field in ("site_id", "approach_id", "branch_id", "evidence_ref"))
        evidence = reference_provenance(row, base) if identified else "unverified"
        if key in refs:
            refs[key] = {"provenance": "ambiguous_reference"}
        else:
            refs[key] = dict(row, provenance=evidence)
    return refs


def assess_video(candidate, ref, labels):
    owner = candidate.get("external_stage")
    if owner in (None, "", UNKNOWN_EXTERNAL_GUIDANCE):
        return "unverified", "external_guidance_state_unverified", "unverified", {}
    if owner != NO_EXTERNAL_GUIDANCE:
        return "unverified", "external_route_or_instruction", "unverified", {}
    if not labels:
        return "unverified", "no_independent_video_label", "unverified", {}
    if not ref:
        return "unverified", "oem_branch_identity_unverified", "unverified", {}
    if ref.get("provenance") != "verified":
        reason = "ambiguous_oem_branch_reference" if ref.get("provenance") == "ambiguous_reference" else "oem_branch_source_or_hash_unverified"
        return "unverified", reason, "unverified", {}
    relevant = [label for label in labels if label["site_id"] == ref["site_id"]
                and label["approach_id"] == ref["approach_id"]]
    if len(relevant) != 1:
        return "unverified", "ambiguous_or_unmatched_video_approach", "unverified", {}
    label = relevant[0]
    oem_hash = (ref.get("evidence_sha256") or "").strip().lower()
    label_hash = (label.get("evidence_sha256") or "").strip().lower()
    video_hash = (label.get("video_sha256") or "").strip().lower()
    if (label.get("provenance") != "verified" or not label_hash or not oem_hash
            or oem_hash in (label_hash, video_hash)):
        return "unverified", "video_source_hash_or_independent_reference_unverified", "unverified", label
    if (flag(label, "clear") is not True or flag(label, "continuous") is not True
            or flag(label, "nav_inputs") is not False or label["outcome"] == "unknown"):
        return "unverified", "video_clarity_continuity_or_independence_unverified", "unverified", label
    if label["direction"] == "unknown" or not label.get("branch_id"):
        return "unverified", "video_branch_identity_unverified", "unverified", label
    if label["branch_id"] != ref["branch_id"] or label["direction"] != candidate["direction"]:
        result, reason = "disagree", "different_branch_or_direction"
    elif label["outcome"] not in ("exit", "turn") or flag(label, "lane_reachable") is not True:
        result, reason = "unverified", "branch_role_or_lane_reachability_unverified"
    else:
        result, reason = "agree", "same_branch_direction_and_reachable_lane"
    replay = result if label["method"] == "video_only" and flag(label, "nav_invariant") is True else "unverified"
    return result, reason, replay, label


def video_evidence(trace, labels, refs, kst):
    by_candidate = defaultdict(list)
    for row in trace:
        if (row["precheck"] == "visible_preconditions_met" and row["candidate_mono_ns"] is not None
                and 0 <= row["mono_ns"] - row["candidate_mono_ns"] <= 45 * SECOND):
            key = row["session"], row["candidate_mono_ns"], row["direction"], row["city_turn"]
            by_candidate[key].append(row)
    for (session, stamp, direction, city), rows in by_candidate.items():
        first = rows[0]
        ref = refs.get((session, stamp), {})
        last = rows[-1]
        overlapping = [label for label in labels
                       if label["start_mono_ns"] <= last["mono_ns"] and label["end_mono_ns"] >= first["mono_ns"]]
        claims = {label_claim(label) for label in overlapping}
        evaluations = []
        for row in rows:
            coincident = [label for label in overlapping
                          if label["start_mono_ns"] <= row["mono_ns"] <= label["end_mono_ns"]]
            result, reason, replay, label = assess_video(row, ref, coincident)
            evaluations.append((row, result, reason, replay, label))
        # One label can straddle stale samples. A disagreement between claims
        # on the same candidate invalidates even a previously eligible sample.
        first_without_guidance = next(
            (item for item in evaluations if item[0].get("external_stage") == NO_EXTERNAL_GUIDANCE), evaluations[0]
        )
        selected = next((item for item in evaluations if item[1] != "unverified"), first_without_guidance)
        assessed_at, verdict, reason, _, label = selected
        replay_outcomes = {item[3] for item in evaluations if item[3] != "unverified"}
        if len(claims) > 1:
            verdict, reason = "unverified", "conflicting_labels_during_candidate"
            assessed_at, label = first, {}
        replay_verdict = next(iter(replay_outcomes)) if len(replay_outcomes) == 1 and len(claims) <= 1 else "unverified"
        first_replay = next((item for item in evaluations
                             if item[3] == replay_verdict and replay_verdict != "unverified"), None)
        yield {
            "session": session, "candidate_mono_ns": stamp, "direction": direction,
            "source": "carState.vehicleNaviDisplayRoute", "city_turn": city,
            "first_observed_mono_ns": first["mono_ns"], "first_observed_kst": kst(first["mono_ns"]),
            "last_observed_mono_ns": last["mono_ns"], "evaluated_sample_count": len(rows),
            "samples_with_confirmed_no_external_guidance": sum(
                row.get("external_stage") == NO_EXTERNAL_GUIDANCE for row in rows),
            "candidate_age_at_evaluation_s": round((assessed_at["mono_ns"] - stamp) / SECOND, 3),
            "first_evaluation_mono_ns": assessed_at["mono_ns"] if verdict != "unverified" else None,
            "first_independent_replay_mono_ns": first_replay[0]["mono_ns"] if first_replay else None,
            "independent_replay_evidence_sha256": first_replay[4]["evidence_sha256"] if first_replay else None,
            "offline_label_verdict": verdict,
            "independent_replay_verdict": replay_verdict, "verdict_reason": reason,
            "external_stage_at_evaluation": assessed_at.get("external_stage"),
            "external_stages_observed": " ".join(sorted({row.get("external_stage") or "unknown" for row in rows})),
            "video_method": label.get("method"), "video_nav_inputs": flag(label, "nav_inputs"),
            "logged_model_evidence_use": "excluded_nav_conditioning_unverified",
            "site_id": ref.get("site_id"), "approach_id": ref.get("approach_id"),
            "oem_branch_id": ref.get("branch_id"), "video_branch_id": label.get("branch_id"),
            "observed_outcome": label.get("actual_outcome"), "actual_branch_id": label.get("actual_branch_id"),
            "oem_branch_evidence": ref.get("evidence_ref"),
            "oem_branch_evidence_source": ref.get("evidence_source"),
            "oem_branch_evidence_sha256": ref.get("evidence_sha256"),
            "video_evidence": label.get("evidence_ref"),
            "video_evidence_source": label.get("evidence_source"),
            "video_evidence_sha256": label.get("evidence_sha256"),
            "video_input_sha256": label.get("video_sha256"),
        }


def label_metrics(labels, verdicts, control=None):
    counters = Counter(row["independent_replay_verdict"] for row in verdicts)
    opportunities = [row for row in uncontested_labels(labels) if row["method"] == "video_only"
                     and flag(row, "nav_invariant") is True]
    positives = [row for row in opportunities if row["actual_outcome"] in {"exit", "turn"}
                 and row.get("branch_id") and row.get("actual_branch_id") == row["branch_id"]
                 and flag(row, "lane_reachable") is True]
    outcomes = []
    for label in positives:
        start, end = label["start_mono_ns"], label["end_mono_ns"]
        overlaps = [row for row in verdicts
                    if row["first_observed_mono_ns"] <= end and row["last_observed_mono_ns"] >= start]
        matched = any(row["independent_replay_verdict"] == "agree"
                      and row["independent_replay_evidence_sha256"] == label["evidence_sha256"]
                      and row["oem_branch_id"] == label["actual_branch_id"]
                      and start <= row["first_independent_replay_mono_ns"] <= end for row in overlaps)
        if matched:
            outcomes.append(False)
        elif control and all(row["independent_replay_verdict"] != "unverified" for row in overlaps):
            samples = control.window(start, end)
            times = [start, *(timestamp(sample) for sample in samples), end]
            if (samples and all(fresh(row, "carState") and external(row) == NO_EXTERNAL_GUIDANCE for row in samples)
                    and all(b - a <= SECOND // 2 for a, b in zip(times, times[1:]))):
                outcomes.append(True)
    misses = sum(outcomes)
    assessed_passages = [row for row in verdicts if row["independent_replay_verdict"] == "agree"
                         and row["observed_outcome"] != "unknown" and row["actual_branch_id"]]
    false_agreements = sum(row["observed_outcome"] not in {"exit", "turn"}
                           or row["actual_branch_id"] != row["oem_branch_id"] for row in assessed_passages)
    return {
        "independent_replay_counts": dict(counters),
        "unverified_fraction": counters["unverified"] / len(verdicts) if verdicts else None,
        "labelled_positive_windows": len(positives),
        "positive_windows_with_sufficient_observation": len(outcomes),
        "labelled_positive_windows_without_agreement": misses if outcomes else None,
        "positive_miss_fraction": misses / len(outcomes) if outcomes else None,
        "agreement_with_known_passage": len(assessed_passages),
        "false_agreement_count": false_agreements if assessed_passages else None,
    }
