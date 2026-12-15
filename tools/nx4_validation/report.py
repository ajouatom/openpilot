"""Render the local evidence report."""

CAMERA_COVERAGE = {"all": "수록", "none": "없음", "unknown_or_mixed": "일부 또는 미확인"}


def cell(value):
    return "—" if value is None else str(value)


def packed(values):
    return ", ".join(f"{key} {value}" for key, value in values.items()) or "해당 표본 없음"


def meters(value):
    return "—" if value is None else f"{value:.2f}"


def report(stats, outputs, focus):
    gaps = stats["21_selected_burst_gaps"]
    curve_expiries = stats["21_route_expiry_events"].get("curve_route_2s", 0)
    signed_age = stats["21_curve_expiry_state3_evidence"].get("negative_export_age_topic_time_within_window", 0)
    terminal = stats["21_terminal_45s_expiries"]
    lines = [
        "# NX4 21–25 및 26-7 오프라인 검증",
        "",
        f"기존 rlog 추출 구간 {stats['rlog_segments_from_extraction']}개 중 control·motion·source가 모두 있는 "
        f"{stats['replayed_export_segments']}개를 재생했다. 유효 carrotMan 발행 "
        f"{stats['sources_tsv_rows']:,}개를 사용했다. 결합은 mono_ns, 시각 표기는 CAN clocks 보정 KST다.",
        "",
        "## 21 · 경로 유효시간",
        "",
        f"- 4B9 수신 분류는 {packed(stats['21_route_frame_events'])}이다.",
        f"- 4B9 갱신 누락 경계는 {packed(stats['21_route_expiry_events'])}이다. 선택 버스트 사이 "
        f"{gaps['windows']}개 간격 중 2초 초과는 {gaps['over_2s']}개, 45초 초과는 {gaps['over_45s']}개다. "
        f"마지막 선택 버스트에서 로그 종료까지 관측한 45초 만료 {terminal}건은 버스트 사이 간격 집계의 범위 밖이다.",
        f"- 2초 만료 {curve_expiries}건의 500ms 관측 창에서 상태 3의 carState 나이가 0 이상인 경우는 "
        f"{stats['21_curve_expiries_with_state3_within_500ms']}건이다. 음수 나이만 기록된 {signed_age}건은 "
        "CSV 기준 시각에 signed age를 반영한 토픽 시각이 관측 창에 들어왔으며 보조 근거로 표시했다.",
        "- FF와 길이 오류는 갱신 시각을 바꾸지 않는다. route 2는 리셋 신호이며 목적지 취소와 "
        "재탐색의 원인은 별도 증거가 필요하다.",
        "- 45초 선택 path와 A9 점의 최초 수신 45초는 독립 시계다. 점 투영은 속도 적분 추정이며 "
        "런타임에서 먼저 제거되거나 다른 후보에 가려질 수 있다.",
        "",
        "| A9 수신 KST | 첫 거리 m | 45초 잔여 m | 잔여 근거 | V0 종료 사건 / 거리 m | 마지막 같은 stamp 표시 KST |",
        "|---|---:|---:|---|---|---|",
        *[f"| {row['kst']} | {row['offset_m']} | {meters(row['remaining_at_45s_boundary_m'])} | "
          f"{row['remaining_at_45s_source']} | {cell(row['vnavi_replay_event'])} / "
          f"{meters(row['vnavi_replay_remaining_at_event_m'])} | {cell(row['last_same_stamp_display_sample_kst'])} |"
          for row in outputs["21-turn-clocks"]],
        "",
        "## 22 · LinkClass",
        "",
        f"- 4A3 LinkClass 프레임은 {packed(stats['22_link_class_frames'])}이다. "
        f"등급 3 연속 구간은 {stats['22_class3_runs']}개다.",
        "- 현재 곡선 출력은 신선한 등급 1·2에 한정되며 램프에는 Frwinfo 1–4와 방향 조건도 있다. "
        "등급 3의 실제 도로 유형은 미확인이다. 4DC 미수신 구간은 등급 허용으로도 4DC 곡률을 얻을 수 없다.",
        "",
        "| 등급 3 시작 KST | seg | Frwinfo 프레임 | 4DC 수신 | 겹친 yaw 곡선 | 전방 영상 수록 |",
        "|---|---:|---|---:|---|---|",
        *[f"| {row['kst_start']} | {row['segment_start']}–{row['segment_end']} | {row['frw_counts']} | "
          f"{row['4dc_frames']} | {row['geometric_curves']} {row['curve_directions']} | "
          f"{CAMERA_COVERAGE[row['fcamera_coverage']]} |"
          for row in outputs["22-class3-runs"]],
        "",
        "## 23 · 4DC 거리·곡률",
        "",
        f"- 비패딩 4DC {stats['23_non_padding_profiles']:,}개에서 path/type은 "
        f"{packed(stats['23_path_profile_counts'])}이다. 8/9 동시 관측은 2초 신선도에서 "
        f"{stats['23_path8_path9_frames_2s']:,}개, 선택 path 45초에서 "
        f"{stats['23_path8_path9_frames_45s']:,}개다.",
        f"- 같은 seg·offset·±250ms의 4BF 대응은 {stats['23_4bf_same_offset_frames']}프레임이다. "
        f"속도 적분 도달 결과는 {packed(stats['23_arrivals'])}이다. 대응과 곡률 부호는 후보 해석이다.",
        f"- 같은 분기·접근로에서 영상으로 라벨링한 진출·본선 짝은 {stats['23_matched_sites']}개다. "
        "프레임 반복 수와 실제 주행 횟수는 따로 센다.",
        f"- bus 0의 4B0/2A3 수신은 {stats['bus0_frames']['0x4B0']}/"
        f"{stats['bus0_frames']['0x2A3']}개다. 전체 CAN·sendcan 여부는 기존 can/summary.json 집계에서 "
        f"4B0 {cell(stats['4b0_2a3_all_log_extraction']['0x4B0'])}, "
        f"2A3 {cell(stats['4b0_2a3_all_log_extraction']['0x2A3'])}를 확인했다.",
        "",
        "## 24 · 후보와 선택 사유",
        "",
        f"- 4BF 프레임의 후보 단계는 {packed(stats['24_raw_4bf_gate'])}이다.",
        f"- control.csv의 첫 후보 조건은 {packed(stats['24_display_precheck'])}이다. 한 행에서 동시에 "
        f"충족되지 않거나 미확인인 조건도 별도 열에 기록했다. {packed(stats['24_display_precheck_conditions'])}.",
        f"- 속도 출처 전수 추적은 {packed(stats['24_speed_selections'])}이며, seg별 행 수는 "
        f"{packed(stats['24_selection_trace_by_segment'])}이다. HDA 곡선·램프 출처는 stockJunction과 별개다.",
        "- 외부 경로·유효 안내·페달·반대 방향 지시등은 관측 근거가 있을 때 기록했다. "
        f"선택 행의 지도 근거는 {packed(stats['24_selection_map_stages'])}이다. 지도 발행 부재, "
        "발행 중 비영점 stockJunction 미관측, 비영점 표본의 시각·키·거리 비교를 구분했다. "
        f"전체 결정 추적의 지도 근거는 {packed(stats['24_observed_map_evidence_stages'])}이다. "
        "전체 후보 점수와 런타임 선택 사유는 미확인이다.",
        "",
        "## 25 · 기록된 감속과 가상 상한",
        "",
        f"- 순정 회전·곡선·램프 출처 중 최근 cruiseTarget보다 높은 발행은 "
        f"{stats['25_selections_above_latest_cruise_target']}개다.",
        "- 가상 상한은 기록된 궤적에 대한 비교다. 4DC 상한에는 도달 창을 사후 맞췄으며 "
        "현행 경로 접근성과 후보 선택은 미확인이다. CSV에 횡가속 1.9m/s², 가정 감속 1.2m/s², "
        "목표속도 범위 5–250km/h, cruiseTarget 차이 1km/h, 선행 창 15초와 도달 오차 ±3초를 남겼다.",
        "- 과속카메라·구간단속·방지턱은 신선한 carrotMan.xSpdType과 xSpdDist 또는 해당 발행 출처에서 "
        "관측했다. 코드와 발행 근거 경로는 CSV의 xspd 열에 있다. 외부 안내가 미확인인 기록 OEM 가상 상한은 "
        "비교에 사용한 가정을 별도 열에 표시했다.",
        "- 실측 감속과 vision/순정 상한은 시점을 별도로 기록했다. "
        "선행차·페달·과속카메라·방지턱 열로 감속 원인을 확정할 수 없다.",
        f"- 영상 라벨 본선의 가상 상한 발생 비교 창은 {cell(stats['25_virtual_mainline_review_windows'])}, "
        "라벨 진출·회전의 yaw 시작 전 가상 상한이 없었던 비교 창은 "
        f"{cell(stats['25_labelled_exit_curve_windows_without_prior_virtual_cap'])}개다.",
        "",
        "| 표본 | KST 시작 | 실측 피크 m/s² | vision 상한 KST | 기록 OEM 가상 KST | 4DC 가상 KST | 선행차 / 브레이크 / 방지턱 / 카메라 |",
        "|---|---|---:|---|---|---|---|",
    ]
    for row in outputs["25-virtual-comparison"]:
        segs = range(int(row["start_segment"]), int(row["end_segment"]) + 1)
        if focus and not focus.intersection(segs):
            continue
        if not focus and row["event"] != "decel":
            continue
        fields = ("actual_decel_peak_mps2", "vision_first_kst", "logged_oem_virtual_first_kst",
                  "raw_geometry_virtual_first_kst")
        detail = " | ".join(cell(row[field]) for field in fields)
        confounds = " / ".join(row[f"window_{field}"] for field in ("lead", "brake", "bump", "camera_or_section"))
        lines.append(f"| {row['window_id']} | {row['kst_start']} | {detail} | {confounds} |")
    lines += [
        "",
        "## 26-7 · 독립 영상",
        "",
        f"- 입력 라벨 {stats['26-7_labels']}개. 영상 라벨 평가 {packed(stats['26-7_offline_label_counts'])}, "
        f"독립 재생 판정 {packed(stats['26-7']['independent_replay_counts'])}.",
        f"- 판정 사유는 {packed(stats['26-7_verdict_reasons'])}이다. 외부 안내 부재의 신선한 관측, "
        "출처와 해시가 확인된 증거, 상충 없는 라벨을 모두 요구한다.",
        "- 수동 영상 라벨은 오프라인 평가에만 사용한다. modelV2·desire·조향각·지시등을 "
        "독립 영상 근거에서 제외한다. 독립 재생 증거가 없으면 미확인이다.",
        f"- 정상 진출·회전 누락률은 {cell(stats['26-7']['positive_miss_fraction'])}, "
        f"통과 결과를 확인한 비교에서의 오일치 건수는 {cell(stats['26-7']['false_agreement_count'])}다. "
        "분모가 없으면 —로 표시한다.",
        "",
        "원자료는 상위 폴더의 [CAN 집계](../can/report.md), "
        "[감속·영상 사례](../motion/report.md), [통합 검토](../review-ko.md)와 함께 확인한다. "
        "이 폴더의 CSV에는 판정별 mono_ns와 근거 열이 있다.",
    ]
    return "\n".join(lines) + "\n"
