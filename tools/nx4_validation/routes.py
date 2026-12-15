"""4B9 and road evidence. Timeouts are evaluated on log-monotonic time."""

from bisect import bisect_right
from collections import Counter, defaultdict

from replay_data import SECOND, Timeline, flag, integer, number, timestamp

CURVE_AGE = 2 * SECOND
TURN_AGE = 45 * SECOND


def decode_segment(payload):
    if len(payload) != 8:
        return {"event": "invalid_length"}
    if payload == b"\xff" * 8:
        return {"event": "ff_padding"}
    raw = int.from_bytes(payload, "little")
    path = (raw >> 13) & 63
    route = (raw >> 22) & 3
    offset = raw & 8191
    if route == 2:
        event = "reset_replan_candidate"
    elif route == 3 or path in (0, 63):
        event = "invalid_state"
    elif offset == 8191:
        event = "offset_sentinel"
    else:
        event = "selected" if route == 1 else "unselected"
    return {"event": event, "path": path, "route": route, "offset_m": offset}


class Routes:
    def __init__(self, frames):
        self.frames = [
            {"mono_ns": row["mono_ns"], "segment": row["segment"], "kst": row["kst"],
             **decode_segment(bytes.fromhex(row["hex"]))}
            for row in frames.rows
        ]
        self.signals = Timeline(row for row in self.frames if row["event"] != "ff_padding"
                                and row["event"] != "invalid_length")

    def state(self, now, limit):
        signal = self.signals.before(now, float("inf"))
        if not signal:
            return "unknown_no_prior_4b9", {}
        event = signal["event"]
        if event == "offset_sentinel" and limit == CURVE_AGE:
            # CurveState checks the path sentinel, while SelectedTurn checks offset too.
            event = "selected" if signal["route"] == 1 else "unselected"
        if event in ("selected", "unselected") and now - timestamp(signal) > limit:
            return "update_missing_expired", signal
        return event, signal

    def expirations(self, end_ns):
        result = []
        padding_times = [timestamp(row) for row in self.frames if row["event"] == "ff_padding"]
        for index, signal in enumerate(self.signals.rows):
            following = self.signals.rows[index + 1:index + 2]
            next_ns = timestamp(following[0]) if following else None
            for name, ttl, permitted in (
                ("curve_route_2s", CURVE_AGE, {"selected", "unselected", "offset_sentinel"}),
                ("selected_path_45s", TURN_AGE, {"selected"}),
            ):
                if signal["event"] not in permitted:
                    continue
                then = timestamp(signal) + ttl + 1
                if then > end_ns or (next_ns is not None and next_ns <= then):
                    continue
                padding = bisect_right(padding_times, then) - bisect_right(padding_times, timestamp(signal))
                result.append({
                    "mono_ns": then, "clock": name, "event": "update_missing_expired",
                    "last_4b9_mono_ns": timestamp(signal), "path": signal["path"],
                    "last_4b9_segment": signal["segment"],
                    "ff_padding_before_expiry": padding, "next_non_padding_mono_ns": next_ns,
                    "next_non_padding_event": following[0]["event"] if following else None,
                })
        return sorted(result, key=timestamp)

    def selected_burst_gaps(self, end_ns, expirations):
        bursts = []
        for row in self.signals.rows:
            if (not bursts or row["event"] != bursts[-1][1]["event"] or row["path"] != bursts[-1][1]["path"]
                    or timestamp(row) - timestamp(bursts[-1][1]) > SECOND // 2):
                bursts.append([row, row])
            else:
                bursts[-1][1] = row
        selected = [burst for burst in bursts if burst[0]["event"] == "selected"]
        actual = {(row["last_4b9_mono_ns"], row["clock"]): row["mono_ns"] for row in expirations}
        for index, (_, previous) in enumerate(selected):
            following = selected[index + 1][0] if index + 1 < len(selected) else None
            before = timestamp(previous)
            after = timestamp(following) if following else end_ns
            interruptions = self.signals.window(before + 1, after - 1)
            yield {
                "mono_ns": before, "segment": previous["segment"], "last_selected_kst": previous["kst"],
                "next_selected_mono_ns": timestamp(following) if following else None,
                "next_selected_kst": following["kst"] if following else None,
                "end_observed_mono_ns": after,
                "window": "between_selected_bursts" if following else "archive_end_without_next_selected_burst",
                "duration_s": (after - before) / SECOND,
                "over_2s": after - before > CURVE_AGE, "over_45s": after - before > TURN_AGE,
                "intervening_events": " ".join(sorted({row["event"] for row in interruptions})),
                "actual_curve_expiry_mono_ns": actual.get((before, "curve_route_2s")),
                "actual_selection_expiry_mono_ns": actual.get((before, "selected_path_45s")),
            }

    def resets(self):
        episodes = []
        pending = None
        for row in self.signals.rows:
            if row["event"] == "reset_replan_candidate":
                if pending is None:
                    pending = dict(row, reset_frames=0)
                pending["last_reset_mono_ns"] = timestamp(row)
                pending["reset_frames"] += 1
            elif pending and row["event"] == "selected":
                elapsed = (timestamp(row) - timestamp(pending)) / SECOND
                episodes.append(dict(
                    pending, recovered_mono_ns=timestamp(row), elapsed_s=round(elapsed, 3),
                    interpretation="returned_within_10s" if elapsed <= 10 else "later_route_observed",
                ))
                pending = None
        if pending:
            episodes.append(dict(pending, interpretation="unknown_no_selected_route_recovery"))
        return episodes


def road_code(row):
    first = int(row["hex"][:2], 16)
    return first & 7, (first >> 3) & 7


def road_at(roads, now):
    road = roads.before(now, CURVE_AGE)
    return road_code(road) if road else (None, None)


def class3_runs(roads, profiles, geometry, segments):
    groups = []
    for row in roads.rows:
        if road_code(row)[0] != 3:
            if groups and groups[-1]:
                groups.append([])
            continue
        if not groups or (groups[-1] and timestamp(row) - timestamp(groups[-1][-1]) > SECOND // 2):
            groups.append([])
        groups[-1].append(row)
    for rows in filter(None, groups):
        a, b = rows[0], rows[-1]
        start, end = timestamp(a), timestamp(b)
        curves = [g for g in geometry if g["event"].startswith("curve_")
                  and int(g["start_mono_ns"]) <= end and int(g["end_mono_ns"]) >= start]
        in_run = profiles.window(start, end)
        frw = Counter(road_code(row)[1] for row in rows)
        coverage = {segments.get(seg) for seg in range(int(a["segment"]), int(b["segment"]) + 1)}
        yield {
            "start_mono_ns": start, "end_mono_ns": end, "kst_start": a["kst"], "kst_end": b["kst"],
            "segment_start": a["segment"], "segment_end": b["segment"], "class3_frames": len(rows),
            "frw_counts": " ".join(f"{key}={frw[key]}" for key in sorted(frw)),
            "4dc_frames": len(in_run), "4dc_non_padding_8b": sum(
                len(row["hex"]) == 16 and row["hex"].lower() != "ff" * 8 for row in in_run),
            "geometric_curves": " ".join(row["id"] for row in curves),
            "curve_directions": " ".join(row["event"] for row in curves),
            "fcamera_coverage": "all" if coverage == {True} else "none" if coverage == {False} else "unknown_or_mixed",
            "video_evidence": "archive_fcamera_absent" if coverage == {False} else "no_verified_passage_label",
            "curve_gate": "link_class_excluded",
            "additional_curve_conditions": "no_4dc_frame" if not in_run else "see_profile_and_route_trace",
            "road_type": "unknown_requires_independent_evidence",
        }


def signed_angle(row):
    angle = int(row["hex"][10:12], 16)
    return (angle - 256 if angle >= 128 else angle) * 1.40625


def stub_fields(row):
    payload = bytes.fromhex(row["hex"])
    raw = int.from_bytes(payload, "little")
    return raw & 8191, (raw >> 13) & 63, (raw >> 21) & 7, payload[3], payload[4]


def position_valid(row):
    if not row:
        return None
    raw = int.from_bytes(bytes.fromhex(row["hex"]), "little")
    return (raw & 8191) != 8191 and ((raw >> 21) & 511) < 510


def stub_trace(stubs, routes, roads, positions, kst):
    for row in stubs.rows:
        if len(row["hex"]) != 16 or row["hex"].lower() == "ff" * 8:
            continue
        now = timestamp(row)
        offset, path, subtype, code, attrs = stub_fields(row)
        angle = signed_angle(row)
        turn_state, chosen = routes.state(now, TURN_AGE)
        curve_state, _ = routes.state(now, CURVE_AGE)
        road = roads.before(now, SECOND)
        road_class = road_code(road)[0] if road else None
        position = positions.before(now, SECOND)
        pos = position_valid(position)
        checks = {}
        if code != 0xA9:
            reason = ("exit_stub" if code == 0x49 else "merge_stub" if code == 1
                      else "unknown_branch_code")
        else:
            checks = {
                "subtype": "pass" if subtype == 0 else "a9_subtype_rejected",
                "selected_path_state": "pass" if turn_state == "selected" else turn_state,
                "path_identity": "unknown_no_selected_path" if turn_state != "selected" else
                "pass" if chosen["path"] == path else "a9_path_mismatch",
                "valid_bit": "pass" if attrs & 8 else "a9_valid_bit_clear",
                "distance": "pass" if 1 <= offset <= 2000 else "a9_distance_outside_gate",
                "angle": "pass" if 45 <= abs(angle) <= 135 else "a9_angle_outside_gate",
                "road": "unknown_fresh_road" if road_class is None else
                "pass" if road_class in (0, 5) else "a9_road_gate",
                "position": "unknown_fresh_position" if pos is None else "pass" if pos else "a9_position_gate",
            }
            reason = next((check for check in checks.values() if check != "pass"), "a9_frame_eligible")
        yield {
            "mono_ns": now, "segment": row["segment"], "kst": kst(now), "code": f"0x{code:02X}",
            "path": path, "subtype": subtype, "offset_m": offset, "angle_deg": angle, "road_attr": attrs,
            "link_class": road_class, "position_valid": pos, "candidate_stage": reason,
            "candidate_conditions": " ".join(check for check in checks.values() if check != "pass"),
            **{f"a9_gate_{name}": check for name, check in checks.items()},
            "junction_distance_gate": 0 <= offset <= 2500 if code in (0x49, 1) else None,
            "junction_angle_side": 1 if angle < 0 else 2 if angle > 0 else 0,
            "junction_road_and_frw_gate": road_class in (1, 2) and road_code(road)[1] in (1, 2, 3, 4)
            if road else None,
            "road_mono_ns": timestamp(road) if road else None, "position_mono_ns": timestamp(position) if position else None,
            "curve_route_2s": curve_state, "selected_path_45s": turn_state,
            "latest_4b9_mono_ns": chosen.get("mono_ns"),
        }


def turn_clocks(candidates, routes, trace, roads, positions, travel, control, kst, lifetime=()):
    """Project first-seen A9 deadlines. The runtime may drop a point earlier."""
    events = defaultdict(list)
    for sample in lifetime:
        if sample["event"] != "insert":
            events[integer(sample, "point_first_mono_ns"), integer(sample, "point_side")].append(sample)
    for row in candidates:
        if row["branch"] != "0xA9" or flag(row, "a9_frame_gate") is not True:
            continue
        now = timestamp(row)
        point_expiry = now + TURN_AGE + 1
        run, start = travel.at(now)
        then_run, end = travel.at(point_expiry)
        first_break = None
        path = int(row["path"])
        offset = int(row["offset_m"])
        angle = number(row, "angle_deg")
        side = None if angle is None else 1 if angle < 0 else 2
        replay = min(events.get((now, side), ()), key=timestamp, default={})
        initial_state, initial = routes.state(now, TURN_AGE)
        latest_selection = timestamp(initial) if initial_state == "selected" and initial.get("path") == path else None
        for route in routes.signals.window(now + 1, point_expiry):
            at = timestamp(route)
            if latest_selection is not None and at > latest_selection + TURN_AGE:
                first_break = (latest_selection + TURN_AGE + 1, "selection_age_expired_45s")
                break
            if route["event"] != "selected" or route["path"] != path:
                first_break = (at, route["event"] if route["event"] != "selected" else "selected_path_changed")
                break
            latest_selection = at
        if first_break is None and latest_selection is not None and point_expiry > latest_selection + TURN_AGE:
            first_break = (latest_selection + TURN_AGE + 1, "selection_age_expired_45s")
        for stub in trace.window(now + 1, point_expiry):
            if (stub.get("a9_gate_valid_bit") == "a9_valid_bit_clear" and stub["path"] == path
                    and all(stub.get(f"a9_gate_{gate}") == "pass"
                            for gate in ("subtype", "selected_path_state", "path_identity", "road", "position"))):
                bit_break = (timestamp(stub), "a9_valid_bit_clear")
                first_break = min(first_break, bit_break) if first_break else bit_break
                break
        prior_road = roads.before(point_expiry, SECOND)
        prior_pos = positions.before(point_expiry, SECOND)
        last_published = [sample for sample in control.window(now, point_expiry)
                          if flag(sample, "carState.valid") is True
                          if integer(sample, "carState.turnMonoTime") == now
                          and flag(sample, "carState.cityTurn") is True
                          and integer(sample, "carState.turnSide") == side]
        replay_remaining = number(replay, "point_remaining_m")
        replay_event_confirmed = flag(replay, "point_ambiguous") is False
        replay_expiry = (replay_event_confirmed and replay.get("event") == "point_45s"
                         and timestamp(replay) >= point_expiry)
        projected = (round(offset - (end - start), 2)
                     if run is not None and run == then_run else None)
        before_deadline = (replay_event_confirmed and timestamp(replay) < point_expiry) if replay else False
        earlier_break = before_deadline or (first_break is not None and first_break[0] < point_expiry)
        remaining_at_deadline = None if earlier_break else projected
        remaining_source = (
            "point_already_removed_in_vnavi26_v0" if before_deadline else
            "observed_route_or_bit_break_before_45s" if earlier_break else
            "motion_integral_at_exact_boundary" if remaining_at_deadline is not None else
            "vnavi26_v0_at_first_update_past_45s" if replay_expiry and replay_remaining is not None else
            "unknown_motion_coverage_or_replay_result"
        )
        yield {
            "mono_ns": now, "kst": kst(now), "segment": row["segment"], "path": path,
            "offset_m": offset, "point_age_expiry_mono_ns": point_expiry,
            "point_age_expiry_kst": kst(point_expiry),
            "projected_remaining_at_45s_m": projected,
            "remaining_at_45s_boundary_m": remaining_at_deadline if remaining_at_deadline is not None else
            round(replay_remaining, 2) if not earlier_break and replay_expiry and replay_remaining is not None else None,
            "remaining_at_45s_source": remaining_source,
            "vnavi_replay_event": replay.get("event"),
            "vnavi_replay_event_mono_ns": timestamp(replay) if replay else None,
            "vnavi_replay_event_kst": replay.get("kst"),
            "vnavi_replay_event_age_s": number(replay, "point_age_s"),
            "vnavi_replay_remaining_at_event_m": replay_remaining,
            "vnavi_replay_ambiguous": flag(replay, "point_ambiguous"),
            "vnavi_replay_source": "vnavi26-v0/point_lifetime.csv" if replay else None,
            "first_observed_route_or_bit_break_ns": first_break[0] if first_break else None,
            "route_or_bit_break_reason": first_break[1] if first_break else None,
            "road_class_at_point_deadline": road_code(prior_road)[0] if prior_road else None,
            "valid_position_at_point_deadline": position_valid(prior_pos),
            "existing_estimated_arrival_mono_ns": row["arrival_mono_ns"],
            "last_same_stamp_display_sample_ns": timestamp(last_published[-1]) if last_published else None,
            "last_same_stamp_display_sample_kst": kst(timestamp(last_published[-1])) if last_published else None,
            "scope": "deadline_projection_runtime_removal_may_be_earlier",
        }


def profile_evidence(profiles, stubs, routes, roads, travel, motion, kst):
    by_offset = defaultdict(list)
    for row in stubs.rows:
        if len(row["hex"]) == 16 and row["hex"].lower() != "ff" * 8:
            offset, path, _, _, _ = stub_fields(row)
            if offset != 8191 and path not in (0, 63):
                by_offset[row["segment"], offset].append(row)
    by_offset = {key: Timeline(rows) for key, rows in by_offset.items()}
    for row in profiles.rows:
        valid = len(row["hex"]) == 16 and row["hex"].lower() != "ff" * 8
        if not valid:
            continue
        now = timestamp(row)
        raw = int.from_bytes(bytes.fromhex(row["hex"]), "little")
        path, offset = (raw >> 13) & 63, raw & 8191
        profile, val0, val1 = (raw >> 53) & 31, (raw >> 33) & 1023, (raw >> 43) & 1023
        span = (raw >> 23) & 1023
        curvature = (1 / (4.4 * (val0 - 511))
                     if profile == 1 and path not in (0, 63) and offset <= 8190
                     and val0 not in (511, 1023) else None)
        signal2, last2 = routes.state(now, CURVE_AGE)
        signal45, last45 = routes.state(now, TURN_AGE)
        selected2 = last2.get("path") if signal2 in ("selected", "unselected") else None
        selected45 = last45.get("path") if signal45 == "selected" else None
        nearby = by_offset.get((row["segment"], offset))
        peers = nearby.window(now - SECOND // 4, now + SECOND // 4) if nearby else []
        closest = min(peers, key=lambda peer: abs(timestamp(peer) - now), default=None)
        arrivals = travel.arrival(now, offset) if curvature is not None else (None, "invalid_profile")
        arrival, alignment = arrivals
        peak = {}
        at_arrival = {}
        if arrival is not None:
            run, _ = travel.at(arrival)
            samples = [
                s for s in motion.window(arrival - 3 * SECOND, arrival + 3 * SECOND)
                if flag_yaw(s) is not None and travel.at(timestamp(s))[0] == run
            ]
            peak = max(samples, key=lambda s: abs(flag_yaw(s)), default={})
            at_arrival = min(samples, key=lambda s: abs(timestamp(s) - arrival), default={})
            if at_arrival and abs(timestamp(at_arrival) - arrival) > SECOND // 4:
                at_arrival = {}
        yaw, speed = flag_yaw(at_arrival), sample_speed(at_arrival)
        link, frw = road_at(roads, now)
        yield {
            "mono_ns": now, "segment": row["segment"], "kst": row["kst"], "path": path,
            "profile_type": profile, "value0": val0, "value1": val1, "offset_m": offset,
            "span_m": span * 2 if span != 1023 else None, "curvature_inv_m": curvature,
            "radius_m": abs(1 / curvature) if curvature else None,
            "curve_route_state": signal2, "curve_path_2s": selected2, "selected_path_45s": selected45,
            "last_4b9_age_s": (now - timestamp(last45)) / SECOND if last45 else None,
            "path8_path9_2s": selected2 == 8 and path == 9,
            "link_class": link, "frw_info": frw, "same_offset_4bf_count_250ms": len(peers),
            "curve_profile_gate": "pass" if curvature is not None else "invalid_profile",
            "curve_road_gate_at_rx": "unknown" if link is None else "pass" if link in (1, 2) else "link_class_excluded",
            "ramp_frw_gate_at_rx": "unknown" if frw is None else "pass" if frw in (1, 2, 3, 4) else "frw_excluded",
            "same_offset_4bf_codes": " ".join(sorted({f"0x{stub_fields(s)[3]:02X}" for s in peers})),
            "nearest_4bf_mono_ns": timestamp(closest) if closest else None,
            "nearest_4bf_delta_ms": (timestamp(closest) - now) / 1e6 if closest else None,
            "nearest_4bf_path": stub_fields(closest)[1] if closest else None,
            "nearest_4bf_angle_deg": signed_angle(closest) if closest else None,
            "arrival_alignment": alignment, "arrival_mono_ns": arrival, "arrival_kst": kst(arrival),
            "arrival_seg": integer(at_arrival, "seg"), "arrival_yaw_deg_s": yaw,
            "arrival_speed_kph": speed * 3.6 if speed is not None else None,
            "arrival_yaw_over_v_inv_m": yaw * 0.017453292519943295 / speed
            if yaw is not None and speed is not None and speed >= 3 else None,
            "peak_yaw_3s_deg_s": flag_yaw(peak), "peak_yaw_mono_ns": timestamp(peak) if peak else None,
        }


def flag_yaw(row):
    return number(row, "livePose.yaw_deg_s") if flag(row, "livePose.yaw_pose_valid") else None


def sample_speed(row):
    return number(row, "carState.vEgo") if flag(row, "carState.valid") else None
