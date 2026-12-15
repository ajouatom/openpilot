"""Compare caps on the recorded trajectory. No vehicle dynamics are simulated."""

from math import sqrt

from decisions import HDA_CURVE, NO_EXTERNAL_GUIDANCE, STOCK, external, fresh
from replay_data import SECOND, Timeline, flag, integer, number, timestamp

LOOKBACK = 15 * SECOND
CAP_DELTA_KPH = 1.0
LATERAL_ACCEL_MPS2 = 1.9
DECEL_MPS2 = 1.2
TARGET_MIN_KPH = 5.0
TARGET_MAX_KPH = 250.0
ARRIVAL_MARGIN = 3 * SECOND
CAMERA_SDI_TYPES = {0, 1, 2, 3, 4, 7, 8, 75, 76}
BUMP_SDI_TYPE = 22
SDI_FIELD_SOURCE = "control.csv:carrotMan.xSpdType+carrotMan.xSpdDist"
SDI_CODE_SOURCE = ("rust/crates/carrot-man/src/serv/projection.rs:update_sdi | "
                   "rust/crates/carrot-man/src/wire.rs:set_x_spd_type,set_x_spd_dist | "
                   "rust/crates/carrot-man/src/serv/tick.rs:sdi_source")


def curve_target_mps(curvature, lateral_accel):
    return min(TARGET_MAX_KPH / 3.6, max(TARGET_MIN_KPH / 3.6, sqrt(lateral_accel / abs(curvature))))


def theoretical_cap(remaining_m, curvature, lateral_accel=LATERAL_ACCEL_MPS2, decel=DECEL_MPS2):
    target_mps = curve_target_mps(curvature, lateral_accel)
    return sqrt(target_mps ** 2 + 2 * decel * max(0, remaining_m)) * 3.6


def virtual_raw_caps(arrivals, travel, start, end):
    """Use future arrival only to associate evidence with a comparison window."""
    for row in arrivals.window(start - ARRIVAL_MARGIN, end + ARRIVAL_MARGIN):
        first = row.get("rx_mono_ns")
        run, origin = travel.at(first)
        if run is None:
            continue
        yield row, run, origin, first


def observed_flags(row, sample, source):
    bump = number(row, "carState.speedBumpDistance") if fresh(row, "carState") else None
    kind = integer(row, "carrotMan.xSpdType") if fresh(row, "carrotMan") else None
    distance = number(row, "carrotMan.xSpdDist") if fresh(row, "carrotMan") else None
    speed_source = source.get("source")
    if speed_source in {"hda_bump", "bump"} or (bump is not None and bump > 0) or (
        kind == BUMP_SDI_TYPE and distance is not None and distance > 0
    ):
        bump_evidence = True
    else:
        bump_evidence = False if bump is not None and kind is not None and (
            kind != BUMP_SDI_TYPE or distance is not None) else None
    camera = (speed_source in {"hda", "hda_section", "cam", "section"} or
              (kind in CAMERA_SDI_TYPES and distance is not None and distance > 0))
    other = {
        "lead": flag(sample, "radarState.lead") if flag(sample, "radarState.valid") else None,
        "brake": flag(sample, "carState.brakePressed") if flag(sample, "carState.valid") else None,
        "gas": flag(sample, "carState.gasPressed") if flag(sample, "carState.valid") else None,
        "long_active": flag(sample, "carControl.longActive") if flag(sample, "carControl.valid") else None,
        "bump": bump_evidence,
        "camera_or_section": True if camera else False if (
            kind is not None and (kind not in CAMERA_SDI_TYPES or distance is not None)) else None,
    }
    return other, kind, distance


def cap_windows(windows, control, sources, motion, profiles, travel, labels, kst):
    arrivals = Timeline(dict(row, rx_mono_ns=row["mono_ns"], mono_ns=row["arrival_mono_ns"])
                        for row in profiles if row["arrival_mono_ns"] is not None)
    for window in windows:
        start, end = int(window["start_mono_ns"]), int(window["end_mono_ns"])
        decel = window["event"] == "decel"
        raw = list(virtual_raw_caps(arrivals, travel, start, end))
        first_raw = first_logged = first_vision = None
        min_accel = None
        flags = {key: set() for key in ("lead", "brake", "gas", "long_active", "bump", "camera_or_section")}
        observed_stock = set()
        sdi_codes = set()
        first_sdi = None
        first_logged_owner = None
        for row in control.window(start - LOOKBACK, end):
            now = timestamp(row)
            source = sources.before(now, SECOND // 4)
            sample = motion.before(now, SECOND // 4)
            if now >= start - int(1.5 * SECOND):
                observed, sdi_kind, sdi_distance = observed_flags(row, sample, source)
                for key, value in observed.items():
                    flags[key].add(value)
                if sdi_kind is not None:
                    sdi_codes.add(sdi_kind)
                    if first_sdi is None and sdi_distance is not None and sdi_distance > 0:
                        first_sdi = now, sdi_kind, sdi_distance
            if now >= start and flag(sample, "carState.valid") is True:
                accel = number(sample, "carState.aEgo")
                if accel is not None:
                    min_accel = accel if min_accel is None else min(min_accel, accel)
            target = number(row, "longitudinalPlan.cruiseTarget") if fresh(row, "longitudinalPlan") else None
            setpoint = number(row, "carState.vCruise") if fresh(row, "carState") else None
            if target is None or not 0 < target < 250:
                continue
            vision = number(row, "carrotMan.vTurnSpeed") if fresh(row, "carrotMan") else None
            if (first_vision is None and source.get("source") == "vturn" and vision is not None
                    and setpoint is not None and 0 < vision <= setpoint - CAP_DELTA_KPH
                    and target <= setpoint - CAP_DELTA_KPH):
                first_vision = now, vision, target
            if source.get("source") in STOCK | HDA_CURVE:
                observed_stock.add(source["source"])
            logged = number(source, "current_curve_speed")
            owner = external(row)
            if (first_logged is None and logged is not None and 0 < logged <= target - CAP_DELTA_KPH
                    and number(source, "curve_distance") is not None and float(source["curve_distance"]) > 0
                    and flag(source, "road_allowed") is True and source["route_state"] in {"0", "1"}
                    and owner in (None, NO_EXTERNAL_GUIDANCE)):
                first_logged = now, logged, target
                first_logged_owner = owner or "unknown_absence_assumed_for_virtual_comparison"
            if first_raw is not None or not raw:
                continue
            run, distance = travel.at(now)
            caps = []
            for profile, candidate_run, origin, rx in raw:
                if run == candidate_run and rx <= now <= profile["mono_ns"]:
                    remaining = profile["offset_m"] - (distance - origin)
                    curvature = profile["curvature_inv_m"]
                    caps.append((theoretical_cap(remaining, curvature), rx, remaining, curvature))
            if caps:
                cap, rx, remaining, curvature = min(caps)
                if cap <= target - CAP_DELTA_KPH:
                    ego = number(sample, "carState.vEgo") if flag(sample, "carState.valid") else None
                    need = None
                    if ego is not None and remaining > 0:
                        need = min(0.0, (curve_target_mps(curvature, LATERAL_ACCEL_MPS2) ** 2 - ego ** 2) / (2 * remaining))
                    first_raw = now, cap, target, rx, remaining, need

        video = [label for label in labels if flag(label, "clear") is True
                 and flag(label, "nav_inputs") is False and flag(label, "continuous") is True
                 and label["start_mono_ns"] <= start <= label["end_mono_ns"]]
        passage = video[0].get("actual_outcome", "unknown") if len(video) == 1 else "unknown"
        confounds = {key: ("present" if True in seen else "not_observed" if seen == {False} else "unknown")
                     for key, seen in flags.items()}
        yield {
            "window_id": window["id"], "event": window["event"], "start_segment": window["start_seg"],
            "end_segment": window["end_seg"], "mono_ns": start, "kst_start": kst(start), "kst_end": kst(end),
            "actual_decel_onset_mono_ns": start if decel else None,
            "actual_decel_peak_mps2": number(window, "peak_a_mps2") if decel else None,
            "min_sample_a_ego_mps2": round(min_accel, 3) if min_accel is not None else None,
            "actual_speed_drop_kph": number(window, "drop_kmh"),
            "actual_plan_source_at_decel_start": window.get("plan_source_at_start"),
            "actual_a_target_at_decel_start_mps2": number(window, "a_target_at_start"),
            "actual_lead_at_decel_start": flag(window, "radar_lead_at_start"),
            "actual_lead_relative_speed_mps": number(window, "radar_lead_rel_mps"),
            **{f"window_{key}": value for key, value in confounds.items()},
            "window_xspd_type_codes": " ".join(str(code) for code in sorted(sdi_codes)),
            "xspd_field_source": SDI_FIELD_SOURCE,
            "xspd_code_source": SDI_CODE_SOURCE,
            "first_positive_xspd_dist_mono_ns": first_sdi[0] if first_sdi else None,
            "first_positive_xspd_dist_type": first_sdi[1] if first_sdi else None,
            "first_positive_xspd_dist_m": first_sdi[2] if first_sdi else None,
            "stock_selections_in_control_samples": " ".join(sorted(observed_stock)),
            "logged_oem_virtual_external_stage": first_logged_owner,
            "virtual_lateral_accel_mps2": LATERAL_ACCEL_MPS2,
            "virtual_decel_mps2": DECEL_MPS2,
            "virtual_target_min_kph": TARGET_MIN_KPH, "virtual_target_max_kph": TARGET_MAX_KPH,
            "virtual_target_delta_kph": CAP_DELTA_KPH,
            "virtual_lookback_s": LOOKBACK / SECOND,
            "virtual_arrival_margin_s": ARRIVAL_MARGIN / SECOND,
            "raw_4dc_arrival_associated_frames": len(raw),
            "raw_4dc_rx_mono_ns": first_raw[3] if first_raw else None,
            "raw_virtual_remaining_at_first_cap_m": round(first_raw[4], 3) if first_raw else None,
            "raw_virtual_constant_a_to_curve_mps2": round(first_raw[5], 3)
            if first_raw and first_raw[5] is not None else None,
            "video_passage": passage, "video_passage_evidence": video[0]["evidence_ref"] if len(video) == 1 else None,
            "mainline_virtual_cap_review": passage == "mainline" and bool(first_raw or first_logged)
            if passage != "unknown" else None,
            "exit_window_without_preceding_virtual_cap": (
                not any(cap and cap[0] < start for cap in (first_raw, first_logged))
                if passage in ("exit", "turn") and window["event"].startswith("curve_") else None
            ),
            **cap_columns("vision", first_vision, start, kst, decel),
            **cap_columns("logged_oem_virtual", first_logged, start, kst, decel),
            **cap_columns("raw_geometry_virtual", first_raw, start, kst, decel),
        }


def cap_columns(prefix, first, start, kst, decel):
    return {
        f"{prefix}_first_mono_ns": first[0] if first else None,
        f"{prefix}_first_kst": kst(first[0]) if first else None,
        f"{prefix}_first_cap_kph": round(first[1], 3) if first else None,
        f"{prefix}_first_cruise_target_kph": first[2] if first else None,
        f"{prefix}_minus_actual_decel_s": round((first[0] - start) / SECOND, 3)
        if first and decel else None,
    }
