# Repository memory

## Public update log

- Before publishing to `carrot-wip`, review the release against the last public version. For substantial user-facing changes, update the root `CHANGELOG.md` in the same release. Keep the README link working.
- Write in Korean, newest first, using the public release date in Korea. Group related commits into one short heading with a brief explanation of what users will notice. Mention affected devices, prerequisites, changed defaults or buttons, required restarts and experimental status when relevant. Link to an existing guide for details.
- Include major features, important behavior changes, significant compatibility changes and fixes that materially affect users. Skip routine tuning, minor UI edits, refactors, tests, packaging bumps, repeated version pins and internal work. If nothing qualifies, leave the log unchanged.
- Check each entry against the public diff. Exclude private vehicle experiments and unpublished features. Distinguish offline models from versions users can run. Never auto-post to Discord as part of this rule.

## Project notes

- 2026-12-18: Restore only the manual right lane indication's 2.5 m clearance
  from right boundary to road edge at samples 0/4/8. Check at request time,
  preserving intent and active holds. Full approach gating lost 12 requests
  versus 5 with this check. Fixed-input replay of 527 segments/68 routes:
  native 471->466, delayed 470->465, external 472->467. Suppresses owner
  12a1/4+0.86 curb case. Video confirms a lost right-turn-lane entry at
  11f5/8+24.29 (2.32 m), and four manual starts delayed 0.30..0.65 s.
  Not all video available, no closed-loop or physical lamp proof. No vehicle
  writes. Private .analysis/scratch/2026-12-18-indicator-edge.

- 2026-12-13: Owner wants route slowing 1–2 s earlier, ATC lane change and
  indicator cancellation on countersteer, and external-only bump control when
  connected. Extend route response by up to 2 s, using at most half of the
  approach distance before the existing plateau. Same-input replay of two
  fast approaches crosses ego speed 1.25/1.41 s earlier. Match executing ATC
  direction to driver torque or explicit fork cancellation even after the
  live cue drops. With one frame of input skew, recorded-input replay retains
  97 right requests after cancellation before the fix and zero after it.
  All 321 bump selections carry external SDI 22, no stock fallback. Preserve
  existing source policy. Desktop checks 1160 and Wiki tests 25 pass. No
  post-change driving or physical lamp validation. Private evidence in work/dec13.

- 2026-12-12 evening: Owner reports late route braking in three uploaded segments
  and authorizes fix/commit/push. All use afc25184a. First turn has route58.7->48.8
  while a released-pedal gas floor holds65; route overrides now last only while
  accelerator is held. Other source policies remain. Second compact turn is
  flattened by80m support; add centred40m circumcircle with30..45deg chord-angle
  fade and real endpoint support. Keep gentle-kink treatment, spatial2s-bounded
  response, factor/floor, passed-bend release and camera/bump/CAN calculations.
  Same-input replay changes right-turn TBT13m46.7->26.5kph; not road validation.
  Five reproductions fail before fix;682 related desktop checks and25 Wiki tests
  pass. Preserve vehicle SPI experiments; this turn requests push, not deployment.
  Private evidence: new-chat/work/route-late-20261212.

- 2026-12-12: Owner replaces fixed5s route lookahead with speed-gap-dependent
  response and requests commit/push to carrot-wip. Centre 80m curvature estimates
  at their middle support point; use original future heading changes to release
  passed bends. Trimmed first40m retain conservative one-sided estimates. Apply
  MapTurnSpeedFactor/floor to physical targets before approach planning. Invert
  d=(u²-target²)/(2a)+u*T, T=clip((vEgo-target)/a,0,2s), lower-bound by target;
  use every intervening constraint. No camera/bump/CAN policy or MPC changes.
  Recorded-input replay is not a prediction of changed driving or road validation.
  Preserve the existing SPI vehicle experiments; no vehicle deployment requested
  in this turn. Private evidence: new-chat/work/route-speed-20261212.

- 2026-12-11: Owner explicitly approves PR622 removal of freeway/city pre-lane
  preparation and automatic left ATC admission, including both settings. Keep
  manual/assistant lane changes, right ATC dashed admission, recent-solid hold,
  earlier-exit and OEM BSD vetoes. Integrate Mapbox token trimming, empty404,
  gzip MVT and externalRouteActive gating; valid arrival instructions retain
  priority over stock TBT even below1m. Add end/stale priority-release checks.
  Submitted gzip path fails four regressions: truncated/corrupt streams escape
  OSError handling and decoded/multimember payloads bypass1MiB bound. Use bounded
  GzipFile reading and normalize decode errors, never caching failed payloads.
  Related desktop914 checks pass/9 skips, final changed tests100 pass. This is
  automated validation, not road validation; retain route-speed and SPI work.

- 2026-12-11: Carnival2e2 has Kick enabled but no ECAN0 0x3C1/8; SPAS CRCs
  are valid, safetyParam188 lacks Kick and no indicator frames are submitted.
  Inspect93 uploaded segments;25 contain lamps. ECAN0 0x417/8 is independent
  lever input: byte5 bits2/4 left/right, byte7 bits0/2 detents, CRC8 poly1D
  init0 xor30.7674 observed frames pass; short releases precede lamp tails,
  held levers persist, hazards alone stay neutral. Counter repeats while idle.
  Bind 0x3C1 or0x417 at fingerprint time, prefer3C1, no runtime substitution
  or model allowlist. Keep SPAS/harness checks, neutral recovery, freshness,
  exclusive output and driver priority. Alternate lever fields are published
  only from the verified Kick observer. No new TX address or Panda firmware
  change.26 monotonic-time-aligned log replays/155094 states recognize12left/
  16right presses and admit a synthetic tap on latest neutral inputs; not
  closed-loop or physical lamp validation.1270 desktop checks/2native skips,
  25Wiki pass; APRK/Panda tests require Linux CI. Private evidence under
  .analysis/scratch/2026-12-11-carnival-bt. No vehicle changes.

- 2026-12-11: Owner authorizes route-turn algorithm replacement, including
  acceleration after curve exit. Replace time_wait with distance-domain v²
  backward braking, retaining separate5s preview and downstream factor/floor.
  Cache route XY/cumulative distance; sample bounded300..800m with NumPy,
  display300m. Fix first-long-segment negative interpolation; retain progressive
  nearest-leg matching. Circumcircle plus legacy conservative curvature bound,
  absolute heading variation protects U-turns. Relax only concentrated small
  kinks with160m forward support,10..20deg fade and at most half curvature;
  sustained arcs/S-bends are not flattened by signed cancellation. Trimming
  travelled points cannot change the forward-only decision. Short endpoints
  use supported spans, never extrapolation; passed curves do not hold speed.
  This supersedes the earlier instruction to retain the old backward profile.
  Desktop605 and parked C4 604 checks pass; native headless HUD draw excluded,
  retained in CI. Four recorded routes/1139 windows keep87 sharp-window limits;
  received sparse gentle kink95->149kph is a calculated candidate, not road
  ground truth. Native replay is faster, not closed-loop validation. Private
  evidence: new-chat/work/route-quality-20261211. No production vehicle install.

- 2026-12-11: Owner requests about5s earlier navigation-polyline turn slowing,
  fixed for now, without a new setting or camera/bump changes. Keep the existing
  backward speed profile; apply a separate current-speed*5s preview afterwards.
  Take the minimum over current/intervening points and the interpolated boundary,
  bounded by available geometry. Long curves cannot consume this extra margin;
  never advance the release past a current curve or skip an intervening bend.
  Keep route/source admission, factor/floor and stock CAN curve policies intact.
  Remove unused camera-CtrlEnd initialization; do not tie route lead to it.
  Related378 desktop checks pass, including production geometry and unchanged
  camera/bump curves. Synthetic constant-speed comparison is not road validation.
  KO/EN guides/catalog/Wiki describe fixed preview and short-route limitations.

- 2026-12-11: Owner1279/1 CAN alert at12:04:58 follows100.150ms in card apply,
  117.592ms carState and112.034ms sendcan gaps; raw CAN remains live/valid.
  radarcan's100ms ego-batch timeout explains immediate disable; the blocking
  subcall is unproven. SPI retry burst starts about2s later. Add bounded wall/CPU
  phase metrics for card/Kick/Hyundai controller and a separate correlated apply
  peak, preserving state-tail peak, CPU placement, timeouts and CAN commands.
  Restore configured camera/bump approach rate and distance for stock/external
  navigation: remove PR610's2s lead and0.8 rate scale, keep stock support and
  separate exit-taper lead. Owner settings25kph/5s/1.5m/s2 remain unchanged.
  Related827 desktop checks and25Wiki checks pass;2 native cases defer to Linux.
  Source route preview's old3s lookup is commented out; no lead-time setting.
  Recorded diagnostics/local tests do not prove the100ms cause or road behavior.
  Private evidence: new-chat/work/drive-20261211. Preserve vehicle SPI experiments.

- 2026-12-10: Owner-authorized parked C4 CPU trials restore selfdrived7->6
  at unchanged FIFO53. Stable Jetson USB intervals: main-thread runnable wait
  selfdrived204->83ms/s, DM119->8ms/s; state-loop p99 period22->19ms, model
  inference41.6->41.5ms. UI tradeoff19.9->18.2Hz in repeated comparison.
  Actual C4 UI0..3,6 trial showed no useful load-sharing gain; keep UI6 and
  do not adopt PR621 wholesale. Other placements/clocks/IRQs remain unchanged.
  UI-only restart inherits the manager's preimported old module; verify live
  thread masks and restart manager for source changes. No driving validation
  or C3 measurements. See docs/camera_core5_trial.md and private new-chat/work/
  coretrial-20261210. Preserve unrelated vehicle SPI experiment files.

- 2026-12-10: Integrate PR620 Tesla Model Y Gen2 receive support, excluding its
  installer remote rewrite. Require Model Y, bus2 0x399/8B, bus0 0x1E5/8B and
  no legacy UI_warning/7B; vehicle body bus needs both 0x3F5/8B and 0x40A/8B.
  Missing belt wiring stays unlatched; enforce new body-frame lengths and replace
  Panda's UI_warning watchdog with VehicleStatus instead of dropping body liveness.
  Preserve legacy radar/settings/FSD/control paths. Ten private NAS segments:
  eight legacy streams/50852 updates match baseline CarState and parser validity;
  two Gen2-format streams pass5954 post-warmup parser updates. Protocol matches
  do not independently identify hardware revisions or prove closed-loop control.
  Local1265 tests/877 subtests pass,49 abstract/nonapplicable skips; Windows CFFI
  test binding groups the packed ID word to match GCC data offset6. Linux CI
  follows publication. Model X retains baseline missing torque-table limitation;
  only its Tesla-specific configuration is tested. No vehicle writes or road test.

- 2026-12-10: Review and integrate PR618 Bosch isolated incomplete-scan grace.
  Skip one incomplete 10 Hz scan without feeding partial slots to association;
  repeated drops within 1 s, malformed/time errors and 300 ms stale data still
  fault. Hold at most 250 ms. Limit acceleration midpoint interpolation to an
  individual object gap below 300 ms as well as a single provider skip; two
  absent-object regressions fail on the submitted PR and pass with this bound.
  734 focused Bosch checks pass with desktop hardware/IPC stubs. A retained
  Elantra rlog gives 600 identical normal provider outputs; injecting one missing
  frame skips once and recovers. This is recorded-input replay, not road proof or
  a fix for the underlying SPI dack_nack. Shared image/NAS validation follows.
  No vehicle writes. Private evidence: new-chat/work/pr618-core-20261210.

- 2026-12-10: CPU placement audit: September22 approved parked C4 A/B/A used
  planner/radarcan4, card/radard5, controls/selfdrived/camera6, model/DM7.
  Later approved display-only changes did not move these critical processes.
  PR617/083ac63f (ssikssik; merged by thftgr December9 22:04 KST) moves
  selfdrived6->7, radard5->4, encoder3->1, touch/display IRQ5->2 and narrows
  background masks; numerical realtime priorities and clock limits stay intact.
  Reviewed author's nine available PRs; no earlier CPU-affinity mutation found.
  PR619 clock options remain separate/unmerged at this audit. Owner morning
  before/after logs verify the new placements. Radar/UI runnable wait improves,
  planner/radarcan and early DM wait worsens; model inference is similar before
  Jetson activity, whose onset coincides with later inference growth. Different
  driving/thermal workloads prevent causal or universal-performance claims.
  Do not treat this audit as approval of a new critical-core policy or as a
  vehicle deployment. CPU changes are reviewed here, not silently reverted.

- 2026-12-10: Restrict lane-change speech to the initiating ATC maneuver.
  Matching navigation direction alone announced manual lever changes. Append
  modelV2.meta.atcLaneChange@38 (default false), latch origin at actual start,
  preserve it through finishing, and clear at wait/off/cancellation. Include
  pre-lane ATC and authenticated native TBT lamp input; ordinary lamps, driver
  levers and explicit remote requests are not proof of ATC origin. This metadata
  only gates audio; steering, speed and lamp admission are unchanged. Twelve
  baseline audio regressions fail; related 1424 local checks pass, 26 native
  cases defer to CI. Serialized publisher/consumer and origin lifecycle tested.
  KO/EN guides and manual ATC Wiki updated. No vehicle writes. Private evidence:
  at/work/atc-audio-origin. Native CI follows publication.

- 2026-12-09: Merge PR615/616 receive definitions; keep EV4 bus-specific RX DBCs
  observational, not active control DBCs. Generalize shared POSITION MAP_LANE_COUNT
  at legacy4B4 bit50/wrapped363 bit114 and SEGMENT_FOW/LANE_COUNT at4B9 bit32/36,
  wrapped099 bit96/100. Map count is not ego lane index; future segment can differ.
  Preserve raw BYTE aliases and unknown codes, no new control consumers. Six-model
  recorded fixtures and existing navigation tests pass. EV4 full-log independent
  decode checks66 of141 added fields across111734 values; other fields not observed
  in this segment. Private work/pr616-receive-audit.json records coverage.
  Settings now start with ATC category and direct General/Stock Navi ATC cards;
  move16 entries, keep all parameter definitions/defaults and menu memberships.
  Lane-change admission stays under Steering. KO/EN guides and Wiki paths updated.

- 2026-12-09: Connect selected-route ADASIS turns to existing optional vNAVI ATC.
  Common 4B9/4BF and wrapped099/09A protocols require calc1, matching path,
  A9/spf0/road_attr bit3, fresh POSITION/HDA and exact frame sizes. MPP is not
  guidance. Consume all ordered segment receipts so a same-batch recalculation
  cannot disappear; padding cannot renew route TTL. Clear on reset/cancel/path
  change/lost liveness/odometer reset/unalignable burst. Ignore sub-metre stopped
  vEgo jitter. Ordinary-road45..135deg turns only; wait1s for neighboring points,
  reject compound/U-turn geometry and bound passage hold35m/8s. Explicit24B TBT
  owns even unknown/cancel icons; once seen, dropout cannot switch to ADASIS.
  Append CarState.vehicleNaviTurnSource@141 to keep source/hold lifecycles distinct.
  Existing external-navigation/Mapbox priority and default-OFF remain; no device
  changes. Owner125c recorded navigation replay12757 updates includes firstleft
  and recalculation release. Seven other full segments: I5/EV6PE same active-route
  format, EV4/PV5 wrapped format plus explicitTBT, I5N/I9 unguided, GV80 alternate
  protocol not promoted. These samples do not prove other cars' actual turn control.
  Related982 local checks incl replay pass;25Wiki checks pass. Publish geometry
  after existing section/bump/ramp decisions so their explicit-TBT policies stay
  independent of this optional ATC input (five integration regressions). KO/EN guides,
  catalog and Wiki explain limits. Native CI follows publication. Private evidence:
  new-chat/work/stub-guidance-20261209/{comparison,atc-replay.json,atc-tests.xml}.

- 2026-12-09: Owner125c06:54..07:07 guidance run:26 rlog/qcamera files SHA-matched
  from verified comma,205157691 bytes.4,159,469 RX frames contain no0x2A3/4DC/4C1.
  Bus0 0x4BF:882 frames,441 padding;69 A9 bit3-OFF then372 bit3-ON.
  0x4B9 calc1 starts06:56:17.927 with A9 bit3 ON06:56:17.952;five route starts,
  explicit calc2 resets and final calc0 at07:06:55.803. Owner recalls OEM then phone;
  Carrot phone-nav connection remains false, so phone screen guidance is unknown.
  Legacy all-FF segments wrongly cleared active route; generalize existing EV4
  padding exclusion to 8B input, without extending its receipt/timeout.Three
  baseline regressions;539 focused checks pass.12,757 recorded-nav updates replay:
  calc1 outputs368->11065, explicit resets/cancel retained, no new A9->TBT commands.
  Shadow route-state replay is not closed-loop validation.No vehicle writes.
  Private new-chat/work/stub-guidance-20261209 has hashes,raw analysis,video/replay.

- 2026-12-09: Review Ioniq5N report against owner PE routes11a6/1250/1257/1258/1259.
  Twelve rlogs inspected;907 Bus0 0x4BF frames:457 MPP0xA9 and450 all-FF.
  Raw/DBC field replay agrees;all MPP rattr bit3 OFF, including+101.25deg.
  Guidance-OFF1257/1258 cannot establish selected-route turns;do not promote
  MPP or adopt report angle/FOW/15m policies without paired guidance evidence.
  Consume all accepted 0x4BF/8B and0x09A/24B stubs, preserving individual receipt
  age/reset/path gates;reject per-frame DLC and path0/63.17 baseline regressions;
  48 focused tests and907-frame replay pass.568 related checks/598 subtests pass;
  parser_can_valid initial-grace expectation also fails unchanged baseline.
  Native CI includes new tests. No settings, vehicle writes or road validation.
  Private scratch new-chat/work/ioniq5n-report stores extraction/replay evidence.

- 2026-12-09: Owner125c last five rlogs read from the verified comma (not yet
  on NAS), SHA-matched. BT Kick taps stop ~1s after first send and typically
  show two raw lamp pulses;11/12.49..18.14 lane change outlasts lamp13.58.
  Count three complete raw blinkerLamp cycles; extend an accepted tap through
  its own same-side starting/finishing state, never an already-running or late
  maneuver. Keep original short admission unless that change starts; revoke
  it at completion even if three-flash indication is still finishing. Healthy
  lamp-only waits cap at4s, active change at15s; driver/input/disconnect/cancel
  interruptions take priority. ACK recovery cannot restart deadlines. Two
  baseline regressions;1024 checks pass/2 Linux-only skips. Recorded-input
  lifecycle replay extends11/13.28 output to18.14, with historical lamp/model
  inputs fixed and taps isolated; it cannot prove new physical flash count.
  No vehicle writes or firmware changes. Private .analysis/scratch/2026-12-09-bt-hold.

- 2026-12-08: Owner1259/5,6 lights four remote taps but native Kick masks every
  lamp from lane admission (FSM stays off). Bind a short steering-input permission
  only to an accepted explicit Bluetooth tap/device; require matching real lamp,
  fresh valid neutral lever and ordinary speed/lane/BSD/torque/FSM gates. Retain
  persistent lamp masks for autonomous indications, low-speed holds and tails;
  end permission on disconnect, stale source, override, replacement or tap end.
  Four baseline regressions reproduced;999 focused checks pass (2 Linux-only
  cases skipped locally), plus25 Wiki checks. Same-input replay admits first
  three, keeps last-left blocked by lane
  conditions. Raw BT journal is absent: tap provenance uses owner report and
  accepted-output diagnostics; replay is not closed-loop/physical validation.
  KO/EN guides, catalog and settings Wiki clarify the behavior. No vehicle
  writes or firmware change. Private scratch .analysis/scratch/2026-12-08-bt-lane.

- 2026-12-08: CarrotAssist0.2.12/code19 connects JSON backup and QR PNG downloads
  to Android document saving, and restore inputs to the system file picker.
  Existing HTTP web QR camera buttons delegate to the phone camera; its returned
  full-size photo uses the existing QR decoder/preview and explicit apply flow.
  No vehicle update, JS bridge, camera permission or broad storage access needed.
  Keep selected-origin/endpoint restrictions, bounded PNG/HTTP data, no redirects,
  temporary capture grants, and cancellation on navigation. Emulator file/QR41,
  recovery/UI115, desktop152 and server backup5 checks pass. Signed18->19 upgrade
  preserves native settings and WebView storage. Physical camera focus/OEM apps
  remain unverified. APK checks updates at launch with6h throttle; user installs.

- 2026-12-05: Owner retires duplicate CanfdBlinkerControl and its parked trials.
  Remove catalog entries, card sender, source mode and legacy firmware TX lease;
  preserve Panda/Kick ACK and piggyback behavior. Reserve old flag4096 and reject
  old/mixed TX configurations. Keep old selection only as an external-output block,
  cleared by explicit compatible Kick selection; never auto-enable a new output.
  Non-camera legacy coverage is not automatically migrated. Kick send-mode now
  shows explicit0/1 choices, saved values unchanged. Extract receive-only stock
  monitor:8000 observations exact;96 synthetic source-loop comparisons/768 packets
  exact across USB/BLE/Kick.22 baseline interface retirement failures,48 corrected
  combinations pass;1485 related local checks/62 skips,250 web and25Wiki pass.
  One broader Windows check lacks fcntl; native safety/build CI follows publication.
  No vehicle writes/flash or physical validation. Private scratch2026-12-05-retire-spas.

- 2026-12-05: Owner124c/7 on66a728a starts ATC at27.148s but waits after
 completion34.299s despite clear space/BSD/front inputs. Hyundai type0 means
 ordinary dashed, not unknown; the12/02 retry mistakenly accepted only type5.
 Admit known white/blue type0 and5 under the same fresh/full safety gates;
 retain geometry admission on cars without OEM marking metadata. Crossing
 was correctly confirmed in this case. Also replace integer-key enum lookup
 for audio direction: real cereal enums have different hashes, dropping every
 recorded cue. Serialized-reader tests now reproduce it.22 baseline failures;
 related1359 pass,26 native cases defer to Linux. Six SHA-matched read-only
 rlog/video files; same-input next admission34.546s without torque versus
 recorded39.395s with torque. No closed-loop/physical guarantee or device writes.
 Private at/work/atc-124c; preserve previous input histories in replay comparisons.

- 2026-12-02: I5PE1233/1237 miss yellow-dashed -> white-dashed ATC admission;
 1237 also waits for next-lane torque. Recheck right executing ATC after0.2s
 fresh permitted dashed/geometry/front-list/BSD input, respecting torque mode,
 driver cancellation and delay. Repeat only after observed crossing/finish;
 keep left/manual confirmation and preparation add-on cancellation separate.
 Announce actual ATC lane starts, not fork phase changes; finish the sentence
 before navigation countdown, while vehicle alerts retain interruption.
 Fifteen baseline counterexamples fail; related1291 +50playback +25Wiki pass,
 26 native-safety cases deferred to Linux. Nine SHA-matched read-only rlogs:
 same-input first admission1233/6+45.991,1237/6+58.399 without driver torque;
 1236/4+26.645 unchanged. Subsequent model/motion stay historical, not closed
 loop or physical validation. No vehicle writes. Private at/work/atc-1233-1237.

- 2026-12-01: Review PR592 before applying its CJK navigation font and lane HUD.
  TMAP laneTurnInfo uses direction bits 1/2/4/8/16/32, not TBT maneuver codes;
  laneAvailableInfo carries direction bits and laneEtcInfo bit0x80 recommends
  a lane. Preserve combined arrows and avoid guessing currentLane index base.
  Reject invalid/stale publisher receipts, invalid counts and excess arrays;
  retain unchanged items under fresh heartbeats and honor clear/disconnect.
  Reserve left/header/TPMS regions and fix U-turn triangle winding. Related
  UI tests155 pass/5 Linux scheduler skips locally, including real cereal
  bridge input. Windows Raylib previews confirm source-font CJK glyphs and
  lane layout at1200..2160 widths; native Linux CI follows publication.
  No settings changes, vehicle writes or on-device rendering validation.

- 2026-11-29: Restore Mapbox TBT/geometry with Waze speed-only input. Separate
  external speed connection from Carrot route ownership across CarrotServ,
  route selection and navd via appended CarrotMan.externalRouteActive. Carrot
  7713/7714 retain priority even without guidance/geometry; ignore Waze while
  connected and require new Waze input after disconnect. Clear unavailable
  Mapbox turns and old next-TBT; preserve stock-navigation exclusion. Four
  targeted cases fail on34932eb, corrected navigation suite121 passes locally
  with real cereal and isolated Params/IPC. KO/EN guides and ATC Wiki updated;
  Wiki25 tests pass. Native Linux CI follows push. No vehicle writes or road
  validation. Private scratch work/check_waze_baseline.txt and navigation runner.

- 2026-11-29: Issue552: backport ARS510 nominal object velocity/0xB4 ego
  calibration, six-bit ACC target IDs, CRC-derived lateral wrap and reserved-bit
  summary rejection from ds-sebastian/ars510-radar. Keep Carrot's fused control
  profile,60-cycle age gate and receiver/fault/display contracts; upstream ACC
  one-point profile needs separate Carrot integration evidence. Nine protocol
  cases expose six baseline failures; related receiver/Toyota suite134 passes.
  Four uploaded RAV4 segments produce4009 reports with unchanged report timing
  and errors; moving B4/vEgo medians0.9870..0.9878 support the correction.
  Published point observations3480->3483, so do not claim identical selection
  or solved stationary pickup. Native CI and automatic NAS replay deployment
  follow publication. No live vehicle writes or closed-loop validation.

- 2026-11-29: Issue586: distinguish fixed km/h settings from cruise presets,
  button increments and thresholds already interpreted in the selected speed
  unit. Web display/edit follows IsMetric; never migrate profiles, raw history
  or existing stored values. Convert fixed units at the editor boundary only,
  preserve no-op entry and special -1, round to existing integer precision.
  Distance uses ft/mi. Long physical/HID/swipe speed steps snap to10mph in
  imperial mode, retaining10km/h in metric mode. KO/EN guides and settings Wiki
  explain the distinction. Local250web/180cruise/58schema/25Wiki checks pass;
  native CI follows publication. No vehicle writes or driving validation.

- 2026-11-29: Latest1231 native short outputs115/335/129ms end healthy with
  source continuation false; sampled video confirms boundary reassignment during
  lane moves. Bound existing manual near-pair retreat by250ms, preserve timer
  across threshold jitter, confirm paired translation before normal completion.
  Keep native2s first-submission minimum; rearm from confirmed crossing, retaining
  dark/fresh intent and steering isolation. External completion avoids following
  next approach.518segments/66routes/580105inputs: native461->459, delayed460->458,
  external462->460, no added requests. One removed is merged continuous same-side;
  one195ms old right disappears before earlier left, video unavailable. Latest14
  starts retained, four short holds reach~2s. TBT return15->20deg:82starts unchanged,
  70ends mean131ms earlier; approach/stop/opposite-zero unchanged. Hold manual-turn
  15deg:18/20 produced next-left suppression under fixed historical lamp feedback.
  1374localpass/62platformskip,25Wiki pass; native CI follows.27rlogs+27qcamera
  recovered after interrupted read-only fetch; source hashes unavailable, two older
  segments missing. No vehicle writes/physical proof. See replay doc and private
  scratch2026-11-29-indicator-fixes/INDEX.md.

- 2026-11-27: Review PR588..591 before applying to carrot-wip. Preserve first
  interrupted-build cutoff, reject failed clean/sync and clock rollback, and only
  certify unchanged build inputs. Share observed CAN-FD brake bit50, SI yaw,
  signed steering-rate reconstruction and fresh ECAN/CAM front BSD; keep eight-
  speed gear clamp GV80-specific and exclude uncalibrated pressure-as-pedal.
  Alternate navigation is protocol-gated, not GV80-only. Require real fresh
  POSITION for section control; persistent camera warning alone is insufficient.
  Curve/ramp and junction acceleration assistance default OFF. Reject unknown
  exit direction, unrelated ramp paths, wrong lengths, expired route/HDA and
  UInt8 lane sentinels; external navigation wins. Exclude uncalled auto-overtake
  code absent from this branch. Contributor source fails12 new counterexamples;
  reviewed source passes all13. Related offline regression2838pass/2skip plus
  later primary-protocol regression; real-parser replay17 full segments across
  nine platform groups passes. Linux startup/native firmware CI follows push.
  Limited replay coverage is not closed-loop deceleration or vehicle validation.
  Update six settings' KO/EN guides and Wiki; no vehicle writes or flash.

- 2026-11-26: Review KINGBEAKSUU736a6665 against real GV80 uploads and native
  forwarding hooks. Camera-SCC LFA FIFO backlog is real; do not claim a complete
  oscillation cure or that angle control is immune. Drain0x12A only after100
  consecutive deep request-ON pops. Never amplify the ordinary next torque step,
  cap skipped step at10, reset confirmation across OFF/low-depth/overflow/init.
  Preserve six slots, prefill2, reuse2, other IDs and existing overflow policy.
  Also reject disallowed DLC/relay TX before it can mutate any control FIFO.
  Contributor counterexamples show0->5->10 becoming0->10 and89ON becoming88ON;
  amended native hook suite420 passes. Fifteen600s C runs cover clock drift,
  oscillating torque, OFF pulses and jitter; frequent89ON/2OFF deliberately keeps
  legacy behavior, including its existing overflow limitations. Windows CFFI
  SPAS failures reproduce on baseline (packet ABI mismatch); Linux/firmware CI
  follows publication. No vehicle flash, settings or physical cure claim.

- 2026-11-25: AGNOS updater imports application -> HARDWARE -> TiciLPA ->
  serial before the full runtime bootstrap. Missing pyserial therefore blocks
  the update UI. Prepare the bundled pure-Python pyserial before agnos_init;
  retain full native bootstrap after OS initialization. Required-package failure
  enters existing startup recovery. Real isolated-venv/Bash call-site tests
  reproduce two baseline failures and verify offline repair, installed reuse and
  failed-install recovery. Related local run54pass; one pre-existing offline
  inventory test fails because bundled idna3.11 is absent from current uv.lock
  (3.19). Add installer tests to native startup CI. No live device installation
  or physical OS update test.

- 2026-11-23: Preserve fresh original camera 0x161 lane display states only on
  real PV5. Keep departure/BSD/boundary, green availability and trailer policy;
  stock orange beats availability. Accept DBC 0/1/2/4/6 plus observed8, with
  per-side legacy fallback. Use controller time for250ms expiry even with no
  CAN traffic; reject wrong-source/template, invalid, ambiguous or older data.
  No lane-control/paint-color inference, geometry, schema or other-car change.
  Local729 checks pass,2native skips. Recorded-input sender comparison covers
  21602 packets across10 segments with display0/1:19204 non-PV5 packets exactly
  match baseline. PV5 preserves125 dashed packets per setting, retaining706
  higher-priority sides. No live vehicle writes or physical display validation.

- 2026-11-22: Route1209/10 on77dd33357a reproduces native ATC right-lamp
  feedback being suppressed by Kick's display-only mask, followed by valid
  front-gap cancellation. Preserve isolation and add a request-bound200ms
  permission only for admitted high-speed TBT; revoke on cancellation/handover.
  Real lamp, independent neutral lever and ordinary lane admission still apply.
  No longer flash duration or relaxed gap/BSD gates. Max setting2000m; explicit
  fresh motorway/expressway uses selected distance, other/unknown roads cap500m.
  Stored400m remains400m. Recorded-input comparison first admits lane change at
  segment+6.720s versus no baseline initiation in that request; no physical or
  closed-loop completion claim.1562 local checks pass,2skip/26Linux-native
  safety deselected,25Wiki checks pass. Native CI follows publication. No device
  writes. See docs/atc_native_lane_20261122.md; private evidence in task
  work/log1209 (full rlog/qcamera SHA-matched to read-only vehicle originals).
  Published bd6e537 passes Linux signal, Jetson, docs and Wiki CI. Correct the
  web catalog test's obsolete500m expectation;31web checks pass locally.

- 2026-11-21: Latest I5PE drives1206/1207 add24 full rlogs+qcamera,48 SHA-matched
  files, read-only retrieval on3d43de5ca6. All28 requests have SPAS and raw lamp
  response, observation-to-lamp503..651ms/mean576. Each repeats unanswered APRK
  400ms wait. Mode1 caches failed probe60s without renewal while stock/ownership
  remain healthy; new ACK, stale stock, lost ownership, settings/clock/expiry
  invalidate. Mode0 and Panda synchronization/driver guards unchanged. Exact
  controller simulation with recorded request windows saves400ms on16/28,
  mean228.6ms; physical improvement unmeasured. Bound confirmed blocked turn peak
  to0.3s/5deg with current torque/yaw; clear on admitted growth/release/opposite/
  curve/invalid. Existing2s rearm/1s-dark remain. Entire491segments/62routes/
  550793inputs: native434->436, delayed410ms433->435, external435->437; twoadded,
  no removed/changed existing requests. Recover1207/10+0.206 right, stilllate;
  added118a/10 lacksvideo/delayedholdclipped. Reject broader rearm/growth causing
  loss or748ms delay. Busy/narrow-model/stale-input misses remain; no zero-false
  rate claim.1238localpass/9skip, two baseline reproductions pass. Full controller
  regression also reproduces/fixes disabled-idle cache cleanup. No device
  writes/actuation. Private scratch2026-11-21-indicator-fixes/INDEX.md and updated
  replay review. CI follows publication.

- 2026-11-20: Owner requests internal CD210 again after disliking Cheddar.
  Restore exact60792584B/f73a9e535523 ONNX, vendored compile_modeld and ordinary
  ModelState together; Carrot Web fixed name is CD210. External eGPU/Jetson
  selections/pins unchanged. Retain isolated Cheddar tools only for explicit
  experiments. Existing startup tree stamp/SCons dependencies rebuild the
  internal artifact. Local272Python+4web checks pass; Linux full build now
  exercises actual CD210 warmup, both camera warps, catch-up and history reset.
  Full native CI follows publication. No live vehicle installation in this task.
  Earlier Cheddar timing success did not establish preferred driving behavior.

- 2026-11-20: Sonata565c34a74e40b91d uploads464/0..1 and466/0..2 on
  a9811adce contain persistent CAN faults, not a UI crash.464 selects classic
  SONATA;466 selects SONATA_2024 with recorded HDA2=0/CameraSCC=0. Physical
  ECAN is bus1 (0x100/32,0x1AA/16,0x1CF/8); LKAS_ALT0x110 is on bus2.
  Enabling HDA2 alone retains this platform's inherited CameraSCC flag and
  still waits for SCC_CONTROL/LFAHDA_CLUSTER on the wrong bus. Normalize the
  existing HDA2+CameraSCC0 selection to stock SCC before deriving capabilities,
  safety and longitudinal policy; explicit CameraSCC modes remain unchanged.
  Current36 CAN-FD platforms x eight setting combinations reproduce one old
  failure (Sonata HDA2 stock), all pass corrected.745 related local checks pass.
  Full CarState/parser replay of five complete rlogs, with parser registration
  clock aligned to recorded time, has23339/23339 valid samples after the initial
  five seconds per route; recorded configurations have23339 invalid. This is
  receive-path replay, not ECU acceptance, physical driving or a live fix.
  Vehicle still needs Sonata2024 selection/HDA2 enabled and restart; no Params
  or device writes performed. Private evidence shares tesla-startup scratch.

- 2026-11-20: Latest-labelled wip device edb4204468f19127 (unidentified, not
  confirmed Tesla) repeatedly exits UI1 on lazy reboot/signal_mode imports;
  tmux diagnostics also cannot import egpu_diagnostics. All helpers are tracked
  in ad0943; mismatched traceback source supports runtime/checkout inconsistency,
  but its cause is unproven. Load these stdlib-only helpers with their callers
  during startup, preserving setting reads and reboot/diagnostic behavior.
  Four isolated caller paths reproduce missing/replaced-helper failure before
  correction and pass afterward (eight cases); no blanket exception suppression.
  This prevents those late imports, not arbitrary damaged installations. No
  reporter device writes or physical recovery proof. Evidence in private
  .analysis/scratch/2026-11-20-tesla-startup/INDEX.md.

- 2026-11-20: Merge PR583 alternate 8-byte0x4B8 PROLONG navigation receiver.
  Owner requests data-based support across Hyundai/Kia/Genesis CAN-FD, including
  EV4/PV5 optional reception, with no GV80 fingerprint gate. Share the existing
  profile policy; retain route/PV5 warning requirements and settings. Exact-length
  admission rejects unrelated same-address payloads; consume primary/alternate
  profiles in timestamp order. Original PR reproduces wrong-length false bump,
  older alternate overwriting newer zone, and EV4 exclusion; final tests pass.
  Scan58 retained GV80-folder logs:141 physical-bus profiles in15segments/two
  GV80s; one log lacks carParams. Navigation-component replay65segments/34routes/
  352327 recorded carState inputs, four modes:50 no-alternate segments unchanged;
  alternate path exactly matches baseline with address remapped4B8->4BE.
  Replay selects the observed navigation bus/format independently of unrecorded
  harness Params, initializes each segment, and fixes recorded speed. It is not
  whole-controller, physical deceleration, or harness-installation validation.
  549 local related checks,25Wiki tests and DBC generation parity pass. CI/NAS
  automatic deployment follow publication. No vehicle writes. Private evidence
  .analysis/scratch/2026-11-20-pr583/INDEX.md.

- 2026-11-20: Owner removes manual left OEM centre-line/marking and right2.5m
  road-edge admission gates. Model/Tesla policy and automatic-steering isolation
  retained. Short<=2s returned/relabelled manual attempt can seed independently
  confirmed same-side turn within3s at10kmh+; fresh opposite boundary approach
  can rearm after1s dark. Driver/input cancellation never seeds recovery.
  Entire retained467segments/60routes/523934inputs against34ce0aa171: native
  365->406, delayed410ms364->405, external366->407;42added/1removed/12changed.
  Recover11f1/1 next right turn and11d5/3 opposite request;1186/3 turn245mslater.
  Do not claim zero regression:118a/9 model turn absent under retained isolation;
  five matched holds shorter, three at recorded lever/changed echo timing,
  two boundary-return.17added events have sampled video,25unavailable; parked-car
  avoidance is also admitted, so false-indication rate unproven.1196localpass/
  9platformskip and25Wiki tests. No vehicle writes/physical proof. CI follows
  publication. Details docs/indicator_replay_20261114.md and private scratch
  2026-11-20-manual-indicator-fix/INDEX.md.

- 2026-11-19 late: Owner explicitly requests Jetson-first Fairy Tale testing
  from ONNX despite official AMD PKL still404; Jetson does not depend on PKL.
  Owner authorizes reboot/temporary Jetson stop while Park/zero/disabled, then
  imposes~5min departure cutoff. Orin Nano8GB/MAXN_SUPER, signedN16 host0cb67d46.
  Fresh vehicle guard and bounded service-restoring supervisor stop inference;
  original host builds hash-verifiedbc125a ONNX in private scratch. NvMap error12
  warning occurs, but timing cache and534724608B staged engine prove builder
  reached plan serialization/write. Repeated SSH heartbeat banner timeout then
  triggers guard kill; no complete atomic plan or inference timing. Do not infer
  fatal model incompatibility/OOM-killer cause from warning alone. Original N16
  service restored, commaactive/ready/error-empty verified; selection/pins unchanged.
  Removed incomplete1300859716B temp directory after process check. Retain ONNX,
  spec/timing cache/log in /opt/carrot-jetlink/fairy-test-20261119 for next session.
  Offline harness uses persistent SSH heartbeat with same4s expiry; not yet device
  tested. No more device work after cutoff. Hold catalog until native comparison
  passes; Jetson-only entry must not advertise unavailable eGPU support.
  Evidence private scratch2026-11-19-fairy-tale and updated review doc.

- 2026-11-19 evening: Owner reconnects comma and authorizes actual Cheddar
  installation plus PR39415 review. Offroad clean tracked checkout fast-forwards
  a9811adce->93c5c6afaf, normal reboot/fresh QCOM SCons build succeeds; installed
  worker passes both camera sizes, changed input/catch-up/reset. Owner READY,
  real1344x760 cameras/core7/FIFO54. Initial1398 live frames mean34.30/max44.97,
  no gaps or invalid pose/odometry. Explicit Park/zero/inactive guarded45s
  Jetlink daemon pause: stable Cheddar820frames mean34.32/max45.21/zeroover50,
  valid outputs/odometry/pose. Deliberate timeout207.41ms causes3-frame gap and
  one invalid odometry; pose valid/no sampled alert. Resume watchdog/finally
  restore daemon; N16 returns~10s later,1406frames mean41.43/max50.03/oneover50,
  all valid. Existing N16 remains active; Cheddar internal fallback retained.
  No model-selection/control Params changes, road/thermal validation. Recovered
  raw evidence and hash-matched scratch bundle/warp; exact unused5319-file
  scratch directory removed, live mmap/runtime retained. Previous final full
  build/model/Jetson/docs CI pass. PR39415 only changes external PKL, sameec91b74
  runtime; configured official LFS returns404 for16882f.../764592225B twice.
  Official Fairy Tale ONNXbc125a.../766137036B hash/checker pass; Light speed2
  contract/slices exact,40CPU recurrent frames finite/parser/cereal pass.
  No NAV inputs. Official Chestnut60samples mean39.39/max39.92, not own hardware.
  Hold Fairy catalog/pins until exact PKL and native external validation.
  See docs/fairy_tale_model_review_20261119.md, updated Cheddar review and
  private scratch2026-11-19-cheddar-install and2026-11-19-fairy-tale.

- 2026-11-19: Owner requests official-condition Cheddar comparison and runtime
  integration, permitting CD210 replacement. Same offroad TICI, core7/FIFO54,
  performance governors/1689600kHz and GPU IRQ7: 500 synthetic full-image calls
  CD21021.62ms/p9521.96/max22.19, official Cheddar31.12/31.33/31.63,
  integrated worker32.59/32.80/32.91; all zero over50ms. Worker confirms affinity
  and priority. Reset first output and two150-frame changing-image/desire runs
  match exactly. Power/IRQ restoration read back after timing tests. Isolate
  exact ec91b74 runtime in the internal worker/compiler; resident state aliases,
  compiled transfers and acknowledged reset preserve fallback/warmup semantics.
  Serialize warp JITs independently to prevent a shared-pickle HCQ parameter
  failure. Native CPU:LLVM compiles actual ONNX;40 alias/separate-state frames
  agree, production worker passes both camera sizes and reset. Replace default
  CD210 ONNX with Cheddar; DM/legacy external and external runtime pins remain.
  CD210-specific optional signal observer stays unavailable for Cheddar.
  No road-load/thermal or physical-driving validation, installed vehicle changes,
  Params/control writes. Device disconnected during a later fresh QCOM compile;
  completion/raw-result retrieval/scratch cleanup await reconnection. Full build
  and broader CI follow publication. See docs/cheddar_model_review_20261118.md
  and private scratch2026-11-19-cheddar-integration.

- 2026-11-18: Cheddar GPU follow-up isolates the first QCOM failure to constant
  Gather history expansion: 225 individual selections produce a388368-byte
  shader, requiring3035 load units in a10-bit field. Command uint32 overflow
  occurs before submission but after HCQ timeline advancement; optimizer retries
  then await the missing signal. Coalesce consecutive selections into nine
  slices without changing order/history; shader3064bytes/24units. Corrected old
  runtime completes180finite recurrent frames;32 desktop Python selection/JIT
  checks pass. Exact upstream ec91b74 compiler/runtime also runs and survives
  saved-artifact checks. State aliases preserve captured outputs and avoid
  separate-copy56.06ms overhead; compiled-readback policy averages33.39ms.
  Synthetic full-image paths500calls: CD21028.70ms/p9534.61/max51.90/1over50;
  Cheddar41.26/p9549.60/max65.74/22over50. Offroad little cores, not road-load
  validation. CPU numerical differences remain characterized, not certified.
  Hold model/default/catalog/runtime-pin replacement; production state/reset/
  recovery integration and representative deadlines remain. No vehicle install
  or Params/control changes. Native CPU CI follows publication. Review
  docs/cheddar_model_review_20261118.md; private scratch2026-11-18-cheddar-runtime.

- 2026-11-18: Owner replaces PR582 point shedding with equivalent computation
  reuse. Decode vision association fields lazily once per lead per detector
  update; retain original short-circuit reads, precise/normal gates and each
  radar point's missing-speed fallback. Reuse unchanged paired-front motion
  metrics and projection. No new setting, input filtering or history/policy
  change. Baseline446fa79624 versus final code matches all11 controller outputs,
  estimates, observations, aliases, continuity and timers on107full segments/
  92routes/128086aligned inputs, both initial sensor preferences256172comparisons.
  Python fallback8segments/9594inputs also exact. Two full-controller slowing
  regressions fail on original PR582 and pass here. Local932native-backed and
  860Python checks pass; desktop timing improves but is not a device latency or
  commIssue cure measurement. Native/full CI and scheduled NAS deployment follow
  publication. No vehicle writes. Private evidence
  .analysis/scratch/2026-11-18-radar-compute/INDEX.md.

- 2026-11-18: Indicator continuity replay now covers467 retained full segments/
  60routes/523934aligned inputs. Bound early manual near-edge retreat by150ms
  paired-rebase memory; uncertain near-line retreat requires same-side torque,
  far-line progress and stable geometry within3s. Opposite driver/input guards
  remain. Consecutive opposite manual turns bridge only the last250ms before
  existing2s/1s-dark rearm, at10kmh+, with current growing steering. Independent
  ordinary detector preserves5kmh admission and survives retained-intent expiry.
  Native363->365, delayed-first-send410ms362->364, external364->366; no previous
  request removed, two existing starts~100ms earlier/same ends, five lane ends
  extended. Video confirms added11d6/0+17.410 and11f5/8+49.368. Todayf5/4 hold
  .200->2.990s, f5/7 .246->2.446s delayed-native. f5/8 cancels after1.700s on
  opposite driver, so two physical flashes not guaranteed. Reject broad history
  causing parking/exit indications and next-signal suppression. Three baseline
  failure shapes reproduced;1184localpass/9platformskip, Wiki25pass. Unknown
  marking/narrow-width/source-delivery misses remain; no whole-corpus truth rate
  or physical lamp proof. No vehicle writes. Native/full CI follows publication.
  Evidence .analysis/archive/2026-11-18/indicator-continuity-fixes/INDEX.md.

- 2026-11-18: Review PR581 EV4 wrapped navigation and PR582 radar load shedding.
  Integrate EV4 message selection with the existing navigation policy. Scope
  empty wrapped-route padding and HDA-only availability to EV4, preserving PV5
  and legacy route handling. Tests cover real EV4 camera/HDA payloads, both HDA
  buses, startup caching, mode/route admission and padding timeout. Extended
  inventory covers104segments/23routes/two EV4s, three incomplete tails retained
  only through complete messages. PR0x092 legacy mapping yields impossible
  averages384+ and reproduces false section admission on the recorded payload.
  Remove that unverified position DBC/registration, retain camera/bump/route
  support; both-bus regressions fail before/pass after. Local252 checks pass;
  native/full CI follows publication.
  Hold PR582: exact contributor controller under smooth0.8m/s2 target slowing
  reproduces lost leadCutInRisk/leadsCutIn and changed leadTwo once vLead falls
  through0.5m/s. Existing confirmed holds depend on history beyond common_ok.
  Two deterministic full-controller cases change14/11 frames; this is not a
  replay of a captured maneuver. Reporter I9 route4cd/26..27 does confirm low
  radarState cadence. No vehicle writes or measured physical improvement.
  Private review and raw-log inventory .analysis/scratch/2026-11-18-pr581-582.

- 2026-11-17: Carnival c4dcf95545dafe68 route299/14 on2b202df126 has
  card state_tail71.409ms and per-frame threadCPUmax13.191ms in the same
  aggregate, bounding at least58ms of that tail outside thread CPU execution.
  Original state-publication timing reproduces radarcan inputTimeout within2ms.
  Stock SCC retains mode1/StopReq1 through the fault, while host inactive output
  reaches vehicle CAN at51.223s, TCS ACC_REQ clears38ms later, wheels move451ms
  later. Production builder matches20 packets on mode/stop/acceleration/band.
  Exact waiting operation remains unrecorded. Add bounded cruise phase wall/CPU
  timings for Params, Bluetooth, assistant read/completion and button/total work.
  Existing1Hz card diagnostics retain one correlated state-tail peak with frame,
  refresh flag and receive timestamp. Eight delay-injection and three card-step
  checks cover localization/reset/publication. Fixed recorded-input A/B matches
  all82 scalar helper states on5974 frames, external command channels silent
  assumed. Local331pass/2skip, six Linux-import cases await native CI. Same-device
  stock reference12rlogs/34321SCC pairs agrees bus0/bus2 with no host longActive.
  No historical per-call attribution, live install or physical cure proof.
  Private evidence .analysis/archive/2026-11-17/carnival-299-14.

- 2026-11-17: Evening11ee and morning11ef/f0 add23 full rlogs to retained
  indicator audit, now426segments/55routes/477798aligned inputs. Bound invalid
  lane-width gaps by existing150ms continuity while clearing new-admission time.
  Recover video-confirmed11ee/6+41.508 left crossing; external replay324->325,
  all existing starts/sides/sources/ends exact. Remove duplicate source adjacency
  lookup for fresh already-admitted manual edges. Native Kick samples time after
  reading worker to avoid concurrent publication appearing future-dated, and
  records one bounded request-end diagnostic. Nine baseline regressions reproduced;
  96 source-loop comparisons/768 ordinary packets exact; local1249pass/9skip.
  Reject rearm steering accumulation (new parked-car avoidance indications),
  invalid-width admission accumulation (11ee/9), and broader2s native tail (five
  historical requests suppressed in fixed-input counterfactual). Normal-completion
  minimum retained; two actual f0 short outputs each report two lamp pulses.
  Unknown-left11f0/5, close opposite turn11f0/8 and other intersection misses remain.
  Historical11ef/1 handshake cancellation cause and11ee/0 startup admission remain
  unproven. No vehicle writes/physical cure proof. Details in existing replay doc
  and private .analysis/scratch/2026-11-17-indicator-fixes. Native/full CI follows.

- 2026-11-16: Owner requests at least two visible flashes for manual CAN-FD
  indication. Panda/SPAS manual lane/turn normal completion now has a two-second
  minimum, bound to the first submitted SPAS frame and original model request.
  Common observation keeps the request alive; transport never revives a cancelled
  request. Before first submission, normal completion waits at most two seconds
  from observation start. Driver input, CANCEL/busy, disabling, opposite lamps,
  stale/invalid inputs, geometry/return/timeout still cancel immediately. USB/B1
  use the existing zero-minimum path. No new setting or counted flashes. Local
  1105pass/7platform skips, including delayed first submission and cancellation.
  Actual physical flash count, ECU acceptance and road behavior unverified.
  Native/full CI follows this commit. No live vehicle writes.

- 2026-11-16: Owner requests common indicator decisions for USB2CAN/B1 and
  Panda/SPAS Kick, with settings grouped under Vehicle & Hardware / Indicator
  Control. Kick now consumes the existing blink_source policy through a local
  worker; retains exclusive lease, journal/model isolation and verified driver
  lever priority. Remove separate LaneCrossing detector and model pulse/count
  settings. Keep CanfdBlinkerKick as output selection and KickMode as transport
  choice; existing common setting values/defaults govern indication (mode0 stays
  automatic-off). Retire KickModelMode without migrating it into common choices.
  Source-loop A/B on baseline90430cd1d3:48 comparisons/384 packet records exact;
  shared observer, turn, USB/B1 transport algorithms unchanged. Local1013pass/
  7platform skips. Physical SPAS continuous hold, lamp release and vehicle behavior
  unverified; no vehicle writes. Native/full CI validation follows this commit.
  joongyu01/carrot-wip-dev differs: HyundaiSafetyFlags.CANFD_BLINKER_KICK = 0 there
  (32768 is its PALISADE_CGW_TEST), so KickOutput/common-policy Kick is inert;
  that branch keeps LaneCrossing, the model kick, CanfdBlinkerKickModelMode and
  native remote blinkers. Do not treat them as leftovers on that branch.

- 2026-11-15: Complete retained indicator audit uses baseline b12855935aa,
  403 identified full-log segments/52routes/452218 aligned model frames.
  TBT D+standstill tiny-negative speed invalidates three journeys. Preserve
  Travel epoch only for that confirmed stopped noise; replay61starts yields
  normal completions55->58, inputs4->1, clipped2, all other transitions agree.
  B1 renews fresh authenticated acknowledged hold before metadata read, keeping
  source expiry/local guards; 200ms delayed-read regression fails before/passes
  after. Add timing and eight-exchange diagnostic history. Four historical
  release5 lease_expired events lack ATT timings, physical cure unverified.
  Actual cereal slicing disabled following_road_curve via caught TypeError;
  individual indexing passes real-schema regressions. Manual-turn growth follows
  partial unwind within current pressed intent, recovering11e3/13+53.048..59.288.
  Final requests298->299, existing296 exact starts/two~.10s earlier, all existing
  ends/promotions exact. Reject pre-intent history (new false11d6/0 left) and
  road-edge fallback (lost real11e3/15 left fork). Four unmarked-road false
  indications and two11e5/0 source-delivery misses remain. Full truth labels,
  actual SubMaster receipt/receiver feedback unavailable; no perfect-rate claim.
  Local889indicator+77Bluetooth pass/8platformskip. No live vehicle writes.
  Evidence .analysis/archive/2026-11-15/indicator-fixes/INDEX.md and
  docs/indicator_replay_20261114.md follow-up.

- 2026-11-15: PreparationDeferred previously unwound daemon.main and closed the
  USB/network owner even when only engine readiness/offroad admission was pending.
  EngineHost.preload and its worker outlive Session.close; reconnect does not
  itself restart preparation. Jetson prepare now retains its session, polls STATE
  for the exact resident SHA onroad, resumes verified ENGINE_REQ when resident or
  offroad, and handles an ignition change/stale HELLO without unwinding. New setup
  remains offroad-gated. Setup timeout uses the existing client900s default with
  one-second status/connection checks; inference deadlines are untouched. Real
  transport errors, invalid replies, failed engines and mismatched contracts still
  fail. UI reports resident wait with USB retained. Protocol2/3 framed regressions,
  ignition changes and a simulated40s build covered;217 local related checks pass.
  No reporter device access, physical USB test or confirmed readiness root cause.

- 2026-11-15: Reporter Ioniq5 b4dcfe6ce00fe149 route1c/13..15 on16df8e63
  contains three stationary P/onroad minutes, controls disabled.120 distinct
  connection transitions,24 PreparationDeferred/waiting cycles averaging7.393s,
  no ready state or jetsonPerformance. Each deferral precedes software net-down
  by0.229..0.565s. Internal model3600frames averages25.398ms/max38.925ms,
  zero frame gaps/invalid cameraOdometry; all3600 livePose valid with good flags.
  Current Jetson firmware/Super/loaded model and exact deferral reason unrecorded.
  Loaded=None/wrong SHA while onroad reproduces ignition-off deferral in real
  mac.prepare; this is a candidate explanation, not proof for this device.
  Our Nov14 transition event omitted preparation.message and used error='' on
  every event; SwagLogger interprets presence as ERROR, yielding120 duplicated
  errorLogMessage events. bfcf747adf records bounded reason/model identities,
  uses ERROR only for retrying/blocked, shows ignition-off requirement in UI.
  f636c0b5a2 tests real severity separately from device ZMQ sink.90 local status/
  startup/HUD checks and Linux43680147528 main2596/56skip plus other groups pass.
  No reporter device writes or connection-recovery proof.
  Evidence .analysis/scratch/2026-11-15-ioniq5-route1c.

- 2026-11-15: Owner reports missed turns/lanes and straight-road indications
  after Nov14 fixes. Post-update11e0 evening/11e1 morning run91eb1e86bb and
  B1 release5 exact ELF.35 requests, zero reported driver_override, three
  TWAI0x600 bus-error+TX-failed events, one confirms0 frames/no lamp. Two moving
  holds lose accepted ID while board remains waiting, subreason absent.
  Junction relabel gate erased above30kmh manual-turn onset. Far-boundary-only
  spike erased another approach. Current model lane desire lit on straight
  travel. Tiny negative estimated speeds ended two stopped holds.
  Remove manual-turn relabel gate, bounded150ms far-only spike wait with no
  emission, require current model lane probability plus both boundaries moving
  .15m/.30..55s, permit existing hold at confirmed D standstill abs(v)<.1m/s.
  Capture once-per-request lost-ACK diagnostic and late ownership transitions.
  92836-frame/81-rlog/eight-route fixed-input replay99->102 requests,97 exact,
  one turn .447s earlier, straight false indication removed, four added manual
  requests. Two older additions lack retained video for visual classification.
  Seven regressions fail before correction,898 local checks pass/2skip.
  Normal GitPull/full comma restart.
  CAN transmit fault and moving ACK-loss causes remain unresolved. No live
  writes/actuation or physical proof of Nov15 corrections. Evidence
  .analysis/archive/2026-11-15/indicators, docs/indicator_replay_20261114.md.


- 2026-11-14: SD/NVMe Super image uses reviewed R2 initrd PARTUUID resolution,
  exact-one-device admission, same-disk APP/EFI/DATA, and portable storage format2.
  Official vendor TEGRA_BOOT_STORAGE is deprecated and can remain mmcblk0 when
  EFI is already mounted; validate the mounted EFI against the actual root disk.
  Reuse hash-verified v0.6 ONNX after a redundant network fetch timed out.
  ARM image43584236953 on3903ab9889 passes91/1skip and offline chroot/storage/
  capsule/first-DATA admission checks. Signed N16 runtime stays0cb67d46cc.
  Raw40GiB SHA256fd73ab80fc635a02a6884ec422497f6be986d60535170f58254c20bbdaf2dfd9;
  compressed8538661725B SHA256771644c507b72e96ed5bd69967f8d24bc757b1bf0d7aaff84efab01244fa6743.
  Installer977ebb826d ZIP8563362842B SHA256d2d8058cc82cb0c0e3e9cb712f0fa9ecddfde9a2c48f502ef2a4cd1842be0c62.
  Actual final ZIP extraction/CRC and bundled Python preparation in Korean/space
  path reproduce the raw hash; installed initrd NVMe drivers, helper sources,
  capsule, consumer ordering and clean EFI66012160B free independently read back.
  v0.7.0-super-auto-sd-nvme-preview targets P3767-0005/P3768 bootable JetPack6.x;
  published on NAS with full readback SHA256 and HTTPS checks; GitHub prerelease
  jetson-super-auto-sd-nvme-20261114 points to installer977ebb826d. Final native
  integration43586335520 and full-build43586335505 pass.
  physical new-image SD/NVMe boot, QSPI update and power interruption unverified.
  Evidence .analysis/scratch/2026-11-14-super-sd-nvme. Existing Super devices use
  normal runtime GitPull/restart; automatic firmware installation is image-side.

- 2026-11-14: Owner I5PE07b62e389ed26c81 already has protected R2 SD,36.4.7,
  Super DT, MAXN_SUPER id2/GPU1020MHz. No image rewrite needed for this device.
  Startup route11dd reaches host ready around94s, then comma warp preparation
  takes30.956s. Setup can block20s against the old8s display lease. Add explicit
  bounded setup phases22s, model/warp/active wording and jetlinkConnectionState
  transition events, verified in actual11df/0 full rlog. Live monitor catches one
  false ERROR while warp prepares: sampling time before atomic status read can
  reject a concurrently newer record as future-dated. Two regressions fail before
  and pass after post-read time sampling. Preserve optional clock argument used
  by standalone HUD; initial CI caught that caller and correction passes88 local
  status/startup/HUD checks. Native43585815662 main2571/56skip plus other groups,
  full-build43585815661 pass. Owner pulled/restarted91eb1e86bb in P/zero speed/
  controls disabled, N16 active/MAXN_SUPER verified. Two fixed restarts reach
  active94.420/95.885s after monitor start, no error badge after daemon connection
  starts. Deliberate process-stop stale reports before daemon restart are excluded.
  This tests current installed image and software restart, not new image boot.

- 2026-11-14: I5PE Nov13/14 six drives,60 hash-matched full rlogs on162da468cc,
  show31/33 manual turns with physical onset all2.48..2.50s and60/63 B1 requests
  reporting driver_override. Release4 rejects its persistent0x413 tap echo during
  dark flashes. Release5 remembers confirmed same-side echo first seen during tap,
  closes allowance on post-tap neutral, preserves raw0x3C1/lease/opposite guards.
  Isolated native predicate replay62 captured taps/1820frames rejects62 before,
  zero after; confirmed delivery assumed, running historical ELF/subreason unknown.
  Diagnostic read before STOP logs one b1TapDiagnostic per failed request.
  Manual boundary transient retreat150ms and paired bounded shift tolerance recover
  11d9/2+44.458 and4+21.688. Manual-to-turn promotion preserves request identity
  in11d4/9 and11d5/0. Model-turn requires same-side15deg and3deg/s, blocking false
  left11d9/5+30.346(frame6609). Fixed-input68873frames yields61->62 requests,
  other60 exact starts/sides retained. Below5kmh intent experiment reverted after
  adding a parking indication suppressed the following left turn. Local878pass,
  2platform skips; native MSVC and ESP32 core3.3.5 build pass. B1 release5 app651488B,
  SHA256bf60f950cf3f1334fd9e4fe932a55b45a1e2cf2a2d521207196a6884b79a3b4b.
  Normal GitPull/restart plus existing authenticated idle B1 OTA. No live writes
  or physical hold proof. Details docs/indicator_replay_20261114.md and private
  .analysis/archive/2026-11-14/indicators.

- 2026-11-12: Owner requests SD-only automatic Super firmware provisioning.
  Official NVIDIA capsule path is available. R2 excluded /opt/ota_package and
  mounted EFI read-only; restore official36.4.7 Super capsule from pinned deb
  b7600d3c65be858e8de2b46764221e128f472480fe801b411072d874326adfc2,
  capsule50796752B SHA256fc07e537329561d520052d2e45a09c516ed430369078224971ed70f5bbe1ec2f.
  Image-only bootstrap validates P3767-0005/P3768, bootable36.x<=36.4.7,
  root-SD/EFI/DATA and NVIDIA spec. Stage via vendor capsule helper, temporarily
  remount EFI rw, verify bytes/UEFI request, automatic reboot before GPU users.
  Device-bound durable DATA transaction stops repeated failed updates. Next
  boot verifies capsule status1, changed slot,36.4.7,Super DT and MAXN_SUPER GPU
  ceiling before inference. Already-matching boards only verify power. Keep
  vendor spec discovery/boot verification; serialize its automatic capsule work.
  USB boot screen reports progress/failures. APP remains read-only. Existing
  GitPull does not install image provisioning. Pre36 firmware unable to boot
  this SD still requires NVIDIA's prerequisite path; no arbitrary downgrade.
  Final review found fresh-image DATA admission still requiring last-loaded.json
  after the builder removed reference engines. Withhold the initial0.6 package;
  add an explicit preloaded-model marker and installed-helper chroot admission
  check, preserving legacy completed-runtime checks. Final builder393b98d733
  includes codea4a2c898d5 and EFI dirty-bit repair2b87210c09. ARM image43209977486,
  integration43209977709/full-build43209977573/eGPU43209977711/docs43209977884 pass.
  Native provisioning/storage34pass/1skip; Windows focused39pass/7skip. Actual
  Windows ZIP CRC/bundled-Python preparation matches raw40GiB SHA256
  b2645ce45a6e20a6932ae11338dd9cbf95af52309ebaf8e3a0131a962249886f.
  Compressed8537584278B SHA25634312ff6d9ea216a947f725b80059cc140952992d0282391e50c6dea6796d36c;
  ZIP8562284725B SHA256259fe2b1724256806b4254174c2906f0c6d1a5f863b2ec7dd0730a1d0f5e090c.
  Independent image readback confirms installed sources/capsule/consumer ordering,
  fresh DATA marker and clean EFI with66012160B free. Release
  jetson-super-auto-sd-20261112/v0.6.0-super-auto-preview is a physical-boot
  unverified preview; older v0.5 warns about its first DATA admission issue.
  Physical QSPI update/boot/power interruption and reporter39ms improvement
  unverified. No live device writes. Evidence and publication readbacks in
  .analysis/scratch/2026-11-12-super-bootstrap/final.

- 2026-11-12: Ioniq5 b4dcfe6ce00fe149 route0d/13..15 on d37a6d30 confirms
  host5a2784cc applied but174 samples all super_profile_missing,15W, GPU624.75MHz,
  EMC2133MHz. Device-tree p3767-0005 lacks Super suffix; NVIDIA nvpower.sh
  relinks the public R2 image's existing Super profile to ordinary15W/7W.
  Orin Nano8GB hardware supports Super; exact QSPI version is unrecorded.
  Model56.722ms/all2873over50,727 frame gaps exactly match invalid odometry;
  host execution/completion38.895ms, CPU core means4.9..22%,60..61C/no throttle,
  no USB timeout/disconnect in these segments. CruiseMismatch also present;
  do not infer it shares this cause. Add explicit super_firmware_required.
  N16 host0cb67d46cc4ac448326cc9b272ebfebdc6fde797 signed/published67195643B,
  SHA256 ed22268f318a9db35de78049b0bc88ebfb09df00c9c661c558bb32e23cf98ccd.
  HTTPS/full hash/signature verified, Jetson43177120838 and full-build CI pass.
  SD build43177492508 on ARM64 succeeds with signed N16 in factory/DATA,
  matching ONNX preloaded and board-specific TensorRT engine built first boot.
  Raw40GiB SHA256 8da67d9b1eff6d7843a26c825fac307be82201e08e55549b76332d77f8f0d196;
  compressed8505195694B SHA25629617d9bb36c54768bd8b69685b587efc7520dbb6a57191555b6061048539940.
  Imports/model hashes/privacy/fsck/GPT/systemd graph pass. Physical boot and
  firmware repair remain unverified. No live-device or QSPI writes. Evidence
  .analysis/scratch/2026-11-12-ioniq5-route0d. SD v0.5.0-super-preview published
  on NAS; full NAS readback hashes and public HTTPS installer/image checks pass.
  Windows ZIP8529895780B SHA2566c05b5c05e53922663d58529696ff31f683aec1602121873e2da3509e0a729c5.
  Actual ZIP extraction/CRC and bundled Python preparation in Korean/space path
  reproduce the raw image hash. Physical SD write/boot/performance unverified.

- 2026-11-12: Ioniq5 b4dcfe6ce00fe149 route0b/12..14 on ffa5723e has174
  fresh host samples, all15W/GPU624.75MHz/EMC2133MHz,53..57C,no thermal throttle,
  CPU core means5..23%,5.2GiB available. Model56.864ms and724 frame gaps exactly
  match invalid odometry; no USB disconnect/timeout evidence in these segments.
  Add named NVIDIA MAXN_SUPER startup selection, once-per-boot locking, mode/
  GPU-ceiling verification and explicit missing-profile/reboot/firmware failures
  through host health and route logs. New image units precede Xorg/HUD/inference
  and update-apply candidate GPU validation;
  existing runtime attempts setup before backend imports. NVIDIA reboot prompts
  are declined. Never infer full Super operation from the name alone or flash
  QSPI blindly. N16 host5a2784cc2dc920cf54d2e40e7e4d9dad1c56b955 signed/published,
  67193439B/SHA256 4b48fd829c6aa1aa12422404090eb7e5f87370e8187e3ce99636be2a30166c94.
  HTTPS/signature verified; Linux CI43166733955 main2502pass56skip plus other
  groups and Windows installer pass. Other model host pins unchanged. Public SD
  image binary not rebuilt; image-generation code includes the new service.
  Reporter firmware/profile inventory, physical boot and latency cure await new
  device evidence. An old protected image can still require an early-boot patch
  if NVIDIA rejects its late mode switch. Private scratch2026-11-12-ioniq5-jetson
  and2026-11-12-jetson-auto-super preserve evidence. Normal GitPull/full reboot.

- 2026-11-11: Restore Long Kp/Ki/Kf for identified Ray EV CommaPedal with
  CC_ONLY_CAR/PEDAL_INTERCEPTOR and OP longitudinal. Shared capability gates
  catalog/snapshot and actual speed-PID tuning, startup plus ~1s refresh.
  Ki title corrected to x0.001. Existing defaults100/0/100 and saved values
  retained; old saved values become effective. Related312 tests pass locally.
  Fixed-input production replay of additional Ray00000003/0 matches1713
  baseline commands within2.99e-8. Initial candidate100/50/100 adds mean-.022
  m/s² at46..55s; Ki100 adds-.044. This is an estimate with recorded motion
  fixed. Optimal gains/physical response/incident correspondence unverified.
  Details docs/comma_pedal.md, private archive2026-11-11/ray-tuning.

- 2026-11-11: Ioniq5 b4dcfe6ce00fe149 route8/7..10 on ed157919 confirms
  ShareData0/xiaoge stopped, little-core load64..76%, but model56.29ms and
  Jetson execution/completion39.13ms persist.947 frame gaps match invalid
  odometry. Add root read-only low-priority observer under /run, sampled1Hz,
  nvpmodel30s, CPU/GPU/EMC clocks/limits/load, rails, cooling, memory, topCPU
  processes and server-thread scheduler wait. Cache with age/unavailable status;
  comma jetsonPerformance events bind frame/USBseq/runtime/model and timings.
  Use elapsed-time telemetry requests so dropped frame IDs cannot starve logs.
  N16 signed host f07617011dc02856d1e0ae5fa649908f1d11387b published,67188353B,
  SHA256 13aba9e1ad7068f537529987fdca71778918d74aaf64e73860fb0c120a990909.
  HTTPS/signature verified. Jetson CI42963567764 passes2481/56skip plus other
  groups; Windows installer/eGPU/docs pass. Normal GitPull and full comma/Jetson
  reboot. Other model host pins unchanged. No vehicle install or real Jetson
  sensor/overhead test;39ms root cause awaits new logs. Private evidence in
  .analysis/scratch/2026-11-11-jetson-performance and 2026-11-11-ioniq5-route8.

- 2026-11-11: Keep fixed SCC11 input case attached to Casper ac960474. New
  RayEV53e037b67afdc67d/159e3a01 is CommaPedal. Supplied00000002/0 has no
  longActive and all1385 commands disabled. Additional NAS00000003/0 has
  active37.944..38.753 and43.163..end. At46..55s all900 requests negative
  (mean-.179m/s²), actualmean+.146, speed70.88->75.61km/h, normalizedpedal
  .418..505 and nativegas34..41%, no driver input/lead/currentCANerror/pedal
  fault/TXblock. PID P/F active,I0. Fixed map and PR570 x2 raw scaling need
  vehicle calibration/feedback review. Both handovers restartgas0, ramp.02/40ms,
  raw8pairs reproduce, with about1m/s² decel. Additional route incident match
  unconfirmed. Both rlogsdf90dirty versus suppliedheaderecdd. No production
  change or validated fix. See docs/comma_pedal.md and private Ray archive.

- 2026-11-11: Casper owner supplies normal 1f02/0,1 on older2ea4415ac,
  recorded Nov11 on same ac960474 as Nov9 failure1ef4/12 b1c827468f.
  Fixed10.4m/+0.2 absent in6053 plausible good objects, present2163/2217 bad.
  Both good logs also have canState1 errorPassive/REC255, about4k errorIRQ/s
  versus10k/s bad. Do not identify that passive condition alone as SCC cause.
  SCC receiver/DBC/classic generator/Panda drivers unchanged between commits.
  MAIN and steady-state forwarding audit do not explain difference. Exact
  source SCC-method9150 and isolated full radar-controller3551 A/B outputs
  match, including both versions accepting the bad object. Good dirty=true,
  saved PandaSignatures differs, good early-boot versus baduptime729s confound
  rollback inference. Failure NAS11..14 empty, archived12 available. Upstream
  freeze trigger/causal commit unresolved. No production change. Details in
  docs/casper_scc_input_20261109.md, private archive2026-11-11/casper-version.

- 2026-11-11: Owner requests state2 trial after I5PE11c8/2 rollback with real
  radar lead41 maintained. Camera-SCC final ACCMode1/StopReq1 now promotes
  receding real-lead state1 to SCC_ObjSta2, alongside existing no-lead state0
  fallback. Scope chosen for final stop packets; departure restores normal
  relative-speed mapping. Four regressions fail before, related261 pass after.
  Eight-log full-builder A/B23987calls changes475 object-state/CRC packets,
  23512 identical; acceleration/phase/synthetic-marker outputs agree. OEM
  parity remains partial: I5PE band.04 vs ours.20, target distance, InfoDisplay,
  entry timing and trajectories differ. Prior nine failure entries had state2.
  ESC acceptance and physical hold effect remain unverified. Evidence private
  .analysis/archive/2026-11-11/stop-state-trial and existing stop-object doc.

- 2026-11-10: Use the actual Carrot cruise cancel latch, not cruise enablement
  or a timeout, to pause automatic physical indicator requests until SET/RES or
  +/- clears it. Keep the driver's lever and explicit BT signals independent.
  Ioniq 5 PE 11c5/36 video shows the right-hand split near 56s. Current-state
  right-lane probability was still low; the first two future forecast rows
  agreed before the crossing. The optional model-desire lamp observes these
  only with measured same-side boundary approach and existing ownership gates.
  A/B replay through the lamp policy with a ready receiver: new right request
  at 55.800s; the other 15 segments match. A forecast-owned widening fork
  tracks far-side progress and lane relabeling while same-side intent persists;
  11c5/36 owns one request until 58.698s. Replay does not prove physical light.

- 2026-11-09: Fix the four full-build Bluetooth import failures previously
  reported as pre-existing. Cluster paths expose openpilot/tools as top-level
  tools, hiding root tools/jetlink even with the repository first on sys.path.
  Extend only that legacy package namespace using pkgutil; canonical
  openpilot.tools stays scoped. Fresh-process regressions cover both path orders,
  vehicle-only paths, preloaded tools, real Monitor/Owner and updater imports.
  Four cases reproduce failure before correction; all six pass after. Desktop
  Bluetooth61 pass/one Linux-only skip. This is a production import failure
  under the same path condition; prior CI failure does not establish device safety.
  Reviewed PV5 captures show controlsd NameError, plus signal-camera geometry
  rejection; no tools.jetlink exception in those three captures.

- 2026-11-09: PV5 uploaded process_crash13:30:20 at e318f767 proves controlsd
  repeatedly exits in publish with undefined t_since_plan. Introduced by our
  7d337 stop-object change; the previous state_control/helper checks missed the
  publish scope. Compute plan age from SubMaster in publish. Complete-method
  real-cereal regression reproduces the NameError before correction and passes
  54 cases afterward, including inactive/non-CANFD and stale/invalid inputs.
  Add it to native Signal and full-build CI. Local related97 and F821 check pass.
  Vehicle installation/restart and physical operation require separate evidence.

- 2026-11-09: Casper EV 1ef4/12 has bus2 SCC11 fixed10.4m/+0.2m/s in
  2163/2217 plausible objects, 176 SCC/vision handoffs, original FCA fault297/2990.
  Panda hardwareCAN2/canState1 error-passive has606231 new error IRQs/59.9s;
  this is distinct from logical SCC bus2, whose counter is continuous. Owner
  confirms stock wiring; no proven common electrical root cause. Add confirmed
  current CAN error-storm and recurring raw Casper FCA fault alerts/no-entry/
  disable; AlwaysLateral cannot bypass them. Preserve raw evidence and outgoing
  FCA compatibility handling. Replay confirms CAN0.591s/FCA2.141s into segment.
  Separately owner requests CANFD no-lead signal-stop3m object plus cone; newest
  recurrence log deleted. Archived I5PE stock1138 StopReq packets have object2,
  distance3.4..4.4m; older failure has no-object204.6m/239.4mps. Camera-SCC trial
  fills3m/relative-vEgo/state2 only after final low-speed StopReq/interlocks and
  fresh signal-stop/no-real-lead gates. No radar/model/MPC/aReq/jerk/band change.
  Generated-packet marker drives fresh C3/C4 cone; not ESC acceptance or OEM icon.
  Timestamp-sorted2998-call replay changes681 object/CRC packets,2317 identical.
  Local465/Wiki25 pass; final native42554894007 passes1960+362subtests/40skip,
  131backend+216focused. Full build/control/UI pass; final group retains the same
  four tools.jetlink Bluetooth imports as baseline0df836. Code7d337b0549 plus
  coneb8f7f3b405; NAS scheduled replay7d337 verified1196 frames/hash/public page.
  Normal GitPull/full comma restart, no vehicle installation or physical hold
  proof. See docs/casper_scc_input_20261109.md and docs/canfd_signal_stop_object_20261109.md.

- 2026-11-09: Ioniq 5 PE route 11bb/7 camera shows a manual move into the
  right lane near 37 s. Speed fell from above 30 to 26.43 km/h during approach;
  wheel angle was about 22 degrees. The 30 km/h boundary observer reset.
  Owner requests a 5 km/h minimum for both manual lamp features. Lower the PE
  manual lane observer and external output admission to 5 km/h; manual turns
  already use 5–60. Keep lane geometry, torque, feedback isolation, and the
  separate Tesla/steering thresholds. Low-speed lane relabels do not suppress
  a turn independently supported by driver steering and measured rotation.
  Offline A/B through observation and lamp policy, ready adapter assumed:
  new right request at 36.475 s; unchanged left turn later in this segment.
  In 14 comparison segments all 19 previous requests matched in time and side.
  781 focused tests passed, 7 platform-specific skips. No physical lamp test.

- On 2026-11-08 the owner requests slightly earlier manual turn indications and
  asks about closely spaced turns. ManualTurnIndicator alone uses 42 degrees
  steering/22 degrees growth and 100 ms confirmation. Its next observation
  requires two seconds from last ownership renewal, one continuous dark second
  and fresh steering. Torque duration, yaw/curve rejection, isolation of lamp
  feedback and the other observers' quiet periods are preserved. A/B replay of
  14528 recorded model frames matched all 10 indications on side and segment;
  nine occurred earlier (median advance 0.054 s, maximum 1.253 s). Real lamp
  response and the owner's unrecorded missed turn remain unverified.

- On 2026-11-08 the owner requests voice lane changes to use normal lane-change
  admission and issue the external indicator in parallel. This supersedes the
  external-adapter confirmation prerequisite. Keep native and Tesla signal gates.
  Ioniq 5 PE rlog 11b9/2 records one voice request, same-side physical flashes,
  B1 override without accepted ID, preLaneChange for 3 s and no steering start.
  The 0x413 lever bit outlasts the tap echo window. Receiver subreason is
  unrecorded. A desktop replay of recorded inputs with a bound external adapter
  and absent ACK reproduced the old timeout; new helper starts and requests
  the left lamp on the same frame at segment 20.702 s. No actual crossing proof.

- On 2026-11-08, owner requests an ATC-independent ManualTurnIndicator option.
  DefaultOFF/Ioniq5PE/supported indicator adapter/AutoBlinker1or2. Shared lamp-only
  observer uses5..60km/h, pressed same-side torque150ms/recent800ms, angle45deg
  plus25deg growth, yaw3deg/s and1.5deg rotation/150ms confirmation. Recognized
  matching lane curves suppress admission. Fresh pose/CAN/model and ownership
  gates remain; existing journal/echo/ACK path isolates feedback before steering.
  Return15deg+yaw<=3deg/s/moving300ms ends, opposite pressed torque pastzero
  cancels; stop retains up to30s. ATC/nav/lateral activation are not admission.
  Current14hash-matched logs174387477B plus prior21logs give39081 replayframes,
  27candidates. Current10candidates reviewed with video include one street-right
  turn and nine parking-area/ramp/entry maneuvers; unwanted parking indications
  remain possible. Prior20manual requests have no candidate overlap within4s;
  remaining older candidates lack new video labels, so no false-positive-rate
  claim. Morning right0+45.611s starts0.803s after first pressed torque and ends
  50.164s. Synthetic counterexamples/source ATC0..3 OFF/ON covered; local668 checks
  pass. C3/C4 manual-turn reason; old USB HUD uses driver category/turning reason.
  KO/EN guides/catalog updated. Normal GitPull/full comma restart then opt in.
  No vehicle writes, CAN actuation, model or Jetson bundle; physical lamps untested.
  Private evidence .analysis/scratch/2026-11-08-manual-turn.

- On 2026-11-08, owner requests PR572 Tesla review/integration with code-only
  validation because no Tesla is available. Merge contributor d40c8d247b into
  current Wip, preserving newer native voice indicators and assistant admission.
  Keep existing shared AlwaysLateral initialization default1, excluding PR's
  global default0 change. Tesla gesture now toggles AlwaysLateral; new manual,
  model-desire/path lamp options and CAN traffic-stop remain defaultOFF.
  Traffic stop accepts only vision-backed8byte APP_trafficControl with active
  OP longitudinal; retains other obstacles and normal soft-disable on loss.
  Desktop1042/23subtests pass with32 native-safety cases deferred to Linux;
  Wiki25 and focused Ruff pass. Add native MPC/planner, gesture/default tests
  to full-build CI. Linux Signal42433213035 passes1963/40skip/362subtests plus131;
  eGPU/Jetson/docs pass. First full build passes50 new native checks but one
  gesture test exposes a pre-existing fixture missing set_lane_change_blinkers
  after voice integration. Bind the real helper; desktop full-control11 pass.
  No vehicle writes or physical lamp/braking acceptance.

- CarrotAssist 0.2.10 lets the user copy a Korean or English custom-instructions prompt from the device-name dialog. It shows how to append and save the prompt in ChatGPT. Copying does not modify the user’s ChatGPT account.

- CarrotAssist 0.2.9 gives the Android recognizer left/right phrase hints and explains recognition failures. Keep the final-result confidence, direction agreement and age checks. No live maneuver or cabin accuracy measurement.

- CarrotAssist 0.2.8 phone voice supports numbered results from its most recent search in the same listening session. Bind the position to the displayed row, recheck the parameter before committing, and announce its actual name.

- CarrotAssist 0.2.7 phone voice searches the visible device catalog and writes explicit absolute integer settings without a relay session. Use the existing same-origin setting grant, prepare/commit validation and device readback. Never convert a broad search, ambiguous name or conflicting numerical recognition into a write.

- CarrotAssist 0.2.6 supports foreground Android 12+ on-device speech recognition.
  A local WebView readiness check precedes greeting/listening; no ChatGPT account,
  relay pairing, cloud transcription or MCP grant is required on the direct route.
  Korean/English explicit lane requests use the existing local driving grant and
  vehicle gates. Execute only final, unambiguous recognition, with a bounded
  direction-specific challenge if scores are missing. Opening AutoBlinkerControl
  needs no driving grant. Questions launch the default assistant; repeat them in
  that voice window. Support depends on the installed language model. The rules
  and transport are tested offline; no real maneuver or cabin accuracy claim.

- Voice lane changes retain normal admission on all supported vehicles, with or
  without indicator hardware. Bind optional signaling once per request to an active
  receiver on the current vehicle (AutoBlinkerControl=2), a supported native output,
  or the existing Tesla path. After selection, timeout or loss never falls back to
  unsignaled motion. External BLE/SPAS support follows receiver checks. PEAK/CANable
  retains its verified CAN profile. No live maneuver or actual lamp test.

- 2026-11-07 mini voice follow-up: two correctly transcribed “왼쪽으로 차로 변경”
  refusals with no visible tool call; authenticated readback can_drive=true,
  browser_online=true, last drive request none. Native greeting verifies web
  pairing/connectivity only. The phone disabled both Android assist structure
  and screenshot sharing; neither was changed. Account context in relay 0.7.8
  reports vehicle telemetry as unobserved rather than hard-coded disconnected.
  No live maneuver; this does not force plugin activation in a new mini session.

- CarrotAssist 0.2.5 (code12) startup TTS announces an available device Git update once;
  the native greeting ends before showAssist. No startup question, affirmative handler,
  maintenance proposal or reboot. The optional carrot.tools grant also supports a fixed
  Naver Map launch through updated Carrot Web and the visible Android wrapper. Only
  the installed com.nhn.android.nmap launcher can be requested. Report OS acceptance
  separately from the map actually appearing. No claim of live spoken end-to-end testing.

- CarrotAssist 0.2.4 (code11) moves the microphone into a draggable 68dp
  in-app button with normalized saved coordinates. Toolbar device-name settings
  provide opt-in auto-open once per device discovery, with a greeting/safe-drive
  message and GitPull/restart question when current device Git status verifies a
  nondiverged update, even while driving. No Git or reboot is executed at startup.
  Manual taps skip the greeting. Both paths inspect the active WebView session
  before opening showAssist, with up to 3 transient attempts and foreground
  cancellation. Startup Android assist content is optional; MCP cannot suppress
  all ChatGPT mini preambles. Relay0.7.6 returns explicit no-submit/no-retry
  outcomes for duplicate/conflicting requests without queuing them. Phone tested
  button drag, tap and mini opening; emulator checks include saved position and
  resize. Temporary relay downtime produced a real startup alert during deployment.

- On 2026-11-07 voice follow-up, actual mini conversations showed an unsupported
  response without visible tools and a later 14-second turn with a lane tool call
  and unnecessary dashboard question. Current account can_drive=true; last relay
  request ended unverified (delivery_or_feedback_expired), not confirmed completion.
  Relay0.7.5 caps first-ack wait at about 400 ms, reports queued/first progress
  promptly, and reads latest status immediately on explicit follow-up. Late vehicle
  results keep the same request ID. No automatic retry or scope change. Model
  preambles and tool selection are not under deterministic relay control. No live
  maneuver triggered during diagnosis or tests.

- On 2026-11-07, owner rejects full-app and Samsung pop-up voice UI; keep native
  showAssist mini overlay. Private phone APK0.2.3/code10 was restored to the0.2.2
  behavior; not publicly released and repository Android sources remain0.2.2.
  Outside web touch dismisses ChatGPT mini without activating the underlying tab;
  continuous voice through that dismissal remains unresolved. Do not promise it.
  During drive-permission audit, initial live context was can_drive=false; later
  persisted grant and live Codex/ChatGPT web context verify drive/settings/tools
  true. Do not claim owner never approved, silently union grants, or infer when
  the connection changed. Read-only diagnostics only; no driving request executed.
  Updated stale plugin description that incorrectly said driving unsupported.
  Relay0.7.4 makes clear left/right lane and speed requests tool-first, without
  preamble or context/status/catalog lookups. Existing authorization/vehicle checks,
  expiry/dedup/no-retry remain. Model/network latency is not bounded by prompting.
  29 relay checks and KO/EN docs validator passed. NAS build035779c92085 exited0;
  public health0.7.4 and live request-first instructions verified. No vehicle pull.

- On 2026-11-07 follow-up, cached ChatGPT plugin tool descriptions still demanded
  confirmation after relay0.7.3. Refreshed plugin metadata and verified new text.
  A NEW web conversation then reproduced a separate ChatGPT commit approval card.
  Owner explicitly chose CarrotAssist only Allow all actions/full_access via the
  plugin-management tool; readback verifies custom override, global default stays
  low-risk actions. Old expired approval was denied, not replayed. New conversation
  applied CruiseMaxVals0 240->250 without another approval; independent read250.
  This account choice is NOT an automatic permission for other users. Their app
  setup explains plugin-wide scope, account-owned selection and tool refresh.
  No new OAuth/local drive/tools scopes. Phone0.2.2 unchanged. Background voice
  was already enabled, but owner reported small-overlay dismissal ended voice.
  Started voice in full ChatGPT app, Home->CarrotAssist, touched settings tab;
  green ChatGPT indicator remained and owner confirmed audible reply. External
  assistant window sizing/listening state is not controlled/exposed by our app;
  never label our bridge connection or an invocation flag as confirmed listening.
  KO/EN user guides, KO/EN/ZH helper and Guide-CarrotAssist Wiki document both flows.
  Isolated web build, five focused assistant checks, translation syntax and user
  docs validation pass. Vehicle files were not deployed or restarted this turn.

- On 2026-11-07, owner explicitly rejects repeated conversational confirmation for
  clear, in-range setting commands. Relay0.7.3 treats the original exact target/value
  or adjustment command as authorization; ambiguous requests/AI recommendations
  still require clarification. Internal prepare/commit, bounds, fresh value checks,
  expiry, ownership, readback and history remain; tools maintenance confirmations
  and ChatGPT platform approvals are separate. Old firmware prepared results are
  exposed as confirmation_required=false/commit_required=true, not auto-written.
  Web now refreshes existing same-origin setting permission per new request and
  allows reads during editing; read-only code input focus no longer blocks writes.
  Never replay cached failures/writes when a grant changes. Previous live failure
  said local permission absent, then two live reads returned250; exact earlier
  cause is not established. A later commit queued while phone auto-locked; owner
  unlocked, same request completed once, CruiseMaxVals0 250->240. Separate live
  readback and phone UI both verify240. No vehicle GitPull/restart was performed;
  web fixes are prepared for owner GitPull/reopen. APK stays0.2.2.
  Relay29/web4/Python18 checks and isolated web build pass. NAS0.7.3 is running,
  image9912e4cf1cc2, build exit0/public health/context verified. Initial deployment
  failed because an overbroad version replacement touched cookie dependency;
  restored dependency lock entries, changed only root versions, rebuilt successfully.
  Never globally replace package version strings in lockfiles.
- On 2026-11-07, reproduced the remaining Android0.2.1 offline case: WebStorage
  getOrigins omits localStorage-only origins, and last_address already pointed to
  the new office IP. Android0.2.2(code9) persists bounded origin history and reads
  only local-address hints from this app's legacy WebView storage as an upgrade
  fallback. Actual tokens still come from isolated WebView and relay validation;
  database bytes never authorize a connection. Local grants never gate navigation.
  Signed0.2.2 installed on owner's USB phone; existing account moved from hotspot
  to192.168.0.178 without code or vehicle GitPull. English screen-brightness search
  and actual screen-open acknowledged opened; no setting writes/driving commands.
  Native UI now follows phone language (KO/English fallback), web language remains
  separate; relay0.7.2 consent follows browser language and AI follows user language.
  Java policy72, emulator WebView62/English native screen, MCP29 checks pass.
  NAS0.7.2 built/started exit0 image615f4d14150f; public health and owner online
  status verified after restart. Actual spoken-English accents are not tested.
  Final APK SHA256 c9e4e659a3d0fee217342aa0b14477f9feed5d1413210058eca21db788b62842.
- On 2026-11-07, owner reports overnight/offline use after switching hotspot
  10.225.84.19 to office 192.168.0.178. Discovery worked but WebView storage and
  relay/local grants were origin-bound. Owner explicitly rejects matching the
  previous device as a condition: the Carrot Web currently selected/opened in
  CarrotAssist must become ChatGPT's target, even a different Carrot device.
  Commit2856def933 / Android0.2.1(code8) restores app-owned saved ChatGPT browser
  capabilities from isolated network-blocked WebViews, ranks authenticated account
  activity, relocates the existing relay session, preserves OAuth scopes and
  discards pending screen/settings/drive/Tools requests. No device-identity gate.
  Optional local-permission restoration uses a double-hash/HMAC challenge before
  sending an existing bearer grant; failed/absent/different-device permissions do
  NOT block account/screen connection or create new privileges. Destination-local
  permissions stay in effect. An unreachable address after backgrounding triggers
  discovery. Outside Chrome/Samsung storage is not imported. Uninstall/data reset
  still removes app authorization. Never replay old driving commands on reconnect.
  Python68/MCP27/Java policy66/emulator WebView44 checks and KO/EN docs validation
  pass. NAS0.7.1 built/started exit0(image4b31e0f2f6ca); health/discovery verified,
  existing owner's OAuth survives but still points offline to old IP until phone
  update/reopen. APK0.2.1 release and app-specific update.json(code8) published,
  downloaded hash verified:4f09a0c56b40e92dda8583d334f46e802484f43053c542ccd27625d49f336336.
  Signing identity matches0.2.0. Wiki66be9c5 pushed; both repos0/0. Physical phone
  absent from USB; no live phone network-switch or vehicle command test, no vehicle
  GitPull/restart performed. Owner needs phone app update; local permission recovery
  also needs parked device GitPull/restart. Keep unrelated working changes intact.

- On 2026-11-06, owner requests voice control of Carrot Web Tools buttons and
  novice-readable code-entry instructions. Relay0.7.0 adds separate carrot.tools
  consent plus a stationary-issued local grant; existing scopes never expand.
  Fixed actions use existing Tools jobs: GitPull/sync/HEAD reset, reboot/rebuild,
  calibration reset, deletion, backup, tmux capture/upload request and explicit
  screen-record on/off. Prepare60s -> explain effect -> follow-up confirmation ->
  consume/commit; maintenance rechecks parked/disengaged at dispatch. No shell,
  supplied paths/URLs/commit targets. File/QR/clipboard/repository-reset selection
  remains on the phone. Panels open through existing UI. Reboot/upload/recording
  acceptance is not actual completion; no replay after unknown/expired delivery.
  Job status is owner-bound and returns no logs/backups/IDs. Local job ownership
  is in-memory; after server restart inspect Tools history, do not reissue.
  Setup now separates first registration from Plugins > Installed > CarrotAssist
  > Reconnect; open approval page BEFORE creating code, paste only into that form,
  never mini-mode chat. App labels/KO+EN guides/Wiki clarify Play Store, expiry,
  offline state and new permission. NAS0.7.0 built/started exit0, health and OAuth
  discovery verified. API63/MCP23/focused web8 and isolated build/Ruff pass.
  No APK change, no live vehicle maintenance/drive test or device update; owner
  must parked GitPull/restart/reload and add Tools permission on both sides.

- On 2026-11-06 voice setup follow-up, owner reaches real OAuth consent but reports
  invalid/expired code. Reproduced one possible cause: regenerate account code at
  initial browser lease299s, claim2s later rejects despite298s code validity.
  Relay0.6.1 extends only unpaired browser lease to newly issued account deadline;
  sweeper uses that lease, legacy chat-code expiry remains unchanged. Two new
  regressions plus existing MCP suites20 pass. This does not establish that every
  reported expiry shares this cause. Owner had also pasted codes in mini voice
  chat and confused Play Store with setup link; consent code belongs only in the
  Carrot HTTPS approval form reached via ChatGPT Plugins > Installed > CarrotAssist
  > Reconnect. No phone/vehicle update needed for this server fix. Never request
  that authorization codes be sent in chat or silently expand old scopes.

- On 2026-11-06, owner requests one continuing ChatGPT voice conversation mixing
  settings and direct lane/set-speed commands. Rejects per-command buttons and
  short-local-STT/long-ChatGPT modes. Keep Android0.2.0/default assistant unchanged.
  Owner is departing: prepare/push for later manual GitPull; do NOT update/restart
  vehicle or execute live driving commands. Remote voice-start button was only
  proposed; existing remote targets comma, phone invocation bridge is not added.
  MCP0.6.0 loads VOICE_RULES.md, adds separately consented carrot.drive and a
  separate local stationary-issued grant. Old grants never expand. Clear current
  commands avoid extra conversational confirmation; platform approvals remain.
  Existing lane FSM owns motion with fresh state, BSD/geometry/torque/driver gates,
  Tesla real signal acknowledgement; no synthesized physical/DM input. Speed_up
  uses RES/+ handling, down subtracts an explicit amount, set preserves target;
  active supported longitudinal control only, never engages lateral/control.
  Single request, relay5s/local1s freshness, lane preparation3s, duplicate guard10s,
  no replay after expiry/restart/uncertain feedback. Completion requires lane
  crossing plus FSM finish; set-speed readback is not measured vehicle speed.
  Missing result-file IO cannot restore a consumed rejection. Wakeable polling
  reduces delivery wait, not ChatGPT latency. Fix0.5.1 strict MCP result rejecting
  device step_note. PC new controller20/API49/MCP18/web8, isolated build/Ruff pass.
  Linux Signal CI42202066904 passes1644/362subtests +131,40skips; Jetson CI42202066820
  also passes. Full general build CI remains separate. Runtime owner hashes let
  revocation cancel pending requests even after a web-server restart.
  NAS0.6.0 built/started exit0 and public health/discovery verify new scope; owner's
  driving grant has NOT been added and actual spoken road operation is untested.
  Full parked device restart needed after GitPull, not web-only reload. No API/key
  or APK change. KO/EN guides and Wiki describe experimental scope and setup.

- On 2026-11-06, owner explicitly requests supported driving-setting edits while
  moving. Supersedes the CarrotAssist onroad allowlist below: catalog edits may
  prepare/commit onroad; only initial local permission needs parked/disengaged
  state. Keep denied internal/driver-monitoring switches, scope/origin grants,
  expiry, user confirmation, current-value/definition rechecks and readback/history.
  Owner reports CruiseMaxVals0 250 ->240 incorrectly proposed241: min=1/unit=5
  was mistakenly treated as a value lattice. Unit is a web button increment;
  preserve any in-range explicit integer; round relative calculations to integers
  (half away from zero), reject fractional absolute requests. MCP0.5.1 explains
  this to ChatGPT. No APK change needed. Python21/MCP14/web4 and isolated build
  pass; moving-state tests use fakes, not actual driving or live acceleration edits.

- On 2026-11-06, owner authorizes CarrotAssist public beta with confirmed setting
  changes, automatic update checks, KO/EN guides and Wiki. Android 0.2.0/code7
  retains prototype signing identity; release APK SHA256
  c05c86f2312aa46aaa05bd1ea73f39066c6a7cc49ace88fd3399491bbf433968.
  Release carrot-assist-v0.2.0 and separate carrot-assist-updates/update.json
  are published without changing the repository's general Latest release.
  NAS carrot-mcp 0.5.0/account OAuth adds carrot.settings only by new consent;
  existing permissions never expand silently. Hashed local origin-bound grant,
  single-setting read, 60s proposal, explicit confirmation, fresh state and value
  recheck, readback and voice-source history guard writes. Only display/HUD
  brightness and alert volume may change onroad; other supported integer settings
  need fresh stationary/disengaged state. No real-time vehicle commands or logs.
  Owner's parked device verified through ChatGPT tools: brightness90 ->95 ->90;
  direct Params readback agrees. Phone updated via GitHub verifier/Android installer
  code6 ->7; pairing and local grant survive. Tool refresh after reauthorization
  exposes all11 tools. Actual voice-overlay navigation was tested separately;
  setting writes used ChatGPT text tools, not a spoken-road acceptance test.
  Fix already-open setting rows/cache after applied readback. Python41, MCP14,
  Android discovery33/update15, focused web15 and docs validation pass.
  Free ChatGPT unverified; Gemini custom MCP US/English restrictions and Live
  unverified, no Gemini/legacy Assistant tool integration. No AI API/key on relay;
  each user's ChatGPT allowance applies. Hundreds of clients/load unverified.
  See docs/user/{ko,en}/carrot-assist.md and Wiki Guide-CarrotAssist. Preserve
  private signing material outside Git. Web UI setup uses connection-page/copy
  buttons and actual menu names instead of unexplained OAuth instructions.
  Post-update repeated test applied95; ChatGPT tool-approval delays expired
  successive restoration proposals, then the owner took a phone call. Restore90
  through the normal local param_set API after fresh parked check; direct Params
  verifies90. Do not claim the second restoration completed through ChatGPT or
  that changed-row display was physically verified after the last cache fix.
  ChatGPT may require Allow once in addition to conversational confirmation;
  guides disclose this, and fully hands-free changes remain unverified.

- On 2026-11-06, owner reports eGPU Light/N16 first-inference AMD-7/hang becoming
  permanently rejected. Prior committed code reproduces next-boot denial;
  pinned N16/Flip/Light/Light2 runtime archives hash-check and map-7 to USB wait
  timeout. Recognize exact terminal-7/hang only for those runtimes, retain this
  boot quarantine/internal fallback, allow matching previous-boot verified load.
  No expansion of live recovery. Migrate old reports, keep diagnostics and all
  hash/contract/output/smoke gates. Web KO/EN shows cause and permits offroad-only
  one-shot next-boot verification, bound to model/runtime/failure/boot identity;
  never directly deletes markers, starts GPU or reboots. Desktop416+web19 pass,
  isolated web build/Ruff pass. No vehicle/CAN/model/Jetson writes. Initial fault
  and physical cure unverified; reporter JSONs not supplied. GitPull/full comma
  reboot. See docs/egpu_rejection_recovery_20261106.md.

- On 2026-11-05, owner reports ATC indicator-associated warnings while driving,
  then explicitly requests PC-only fix/test/push and will apply after exercise.
  Full-cereal NAS rlog 11a6/30: receiver unavailable/lease_lost at19:47:56.001,
  model IPC timeout/local fallback167ms later and commIssue soft-disable.
  Both reported indicators are off at failure; this does not prove a turn-on
  trigger or why receiver availability dropped. Sender synchronously waited
  for policy-child exit on the model bridge thread. Reap only that source in
  background after immediate IPC closure; retain synchronous CAN-worker close,
  lease grace and expiry. Gate fresh sources until reaping ends, revoke commands
  on adapter-generation change, log receiver state/error on loss. Real desktop
  child with400ms shutdown reproduces old405ms blocking; new lifecycle tests
  cover loss/change/close, recovery without command replay and CAN close.
  Indicator suites606pass/7Linux-only skips; Ruff passes. No vehicle write,
  restart, firmware or model change. Initial receiver failure and road cure
  remain unverified; user must GitPull/full reboot to load the comma bridge fix.

- On 2026-11-05, owner requests 0.20s coherent-vision replacement while a
  healthy measured front radar lead remains, following ID4 29e/46 on contributor
  model_selector-ha c6eb3b36a. Short visual range/speed outliers replace measured
  281 and drive recorded acceleration dips. Retain current measured values;
  reset confirmation on visual kinematic jumps, revoke on invalid radar/path,
  count model timestamps (not repeated wakeups), preserve new radar matches
  and independent stationary contradictions. No parameter/model/device change.
  New log-derived case passes modes1/2/3; all104logs/504labels have no new failures.
  Existing expectation failures11/10/13, mode3 predecel1 and208unverified remain.
  Full124489frame audit changes677 vision-only L1 frames in33logs to radar,
  no L2/risk identity changes. Local1847pass/4skip and Ruff pass. Actual road
  acceleration untested; NAS graph retains recorded commands. See
  docs/id4_vision_transition_20261105.md; private evidence under .analysis/archive.

- On 2026-11-05, owner requests Light speed 2 b92fc482 as an additional shared
  eGPU/Jetson choice, keeping old Light speed. Official PKL b4dead3e/767228907B,
  ONNX909a1400/768749892B, checkpoint ea2f516f match all metadata; NOO unsupported.
  Pin isolated tinygrad ec91b74/runtime96c6ecc9; upstream includes cast-zero USB
  wrap rule, so retain old backport only for d39227. Add exact-runtime cooperative
  USB wait/captured copies and native compatibility CI. Signed selected-model
  host delivery required. Parked physical testing authorized before19:40; do not
  treat desktop metadata/CI as road acceptance. See docs/light_speed_2_model_20261105.md.
  Published9faaee0ab9; native Light2 five/Jetson2364 checks pass. Owner car retained
  concurrent CAN-task f8e02ee19d, normal comma reboot selects Light2. ONNX downloaded
  on Jetson and reboot requested; owner then explicitly PAUSED Jetson work due to
  CAN-task overlap. No further device changes/tests until resumed. Automatic boot
  update may proceed; actual Light2 engine/inference/road readiness unverified.
  Owner then resumed. Auto-install7c6be06a/ONNX909a1400/FP16 engine matches pin,
  built47s. Actual commaf8e02ee19d boot selectsLight2, snapshotfalse/P/inactive.
  120s/2405frames: mean37.569/P9941.971/max44.868ms, zero>50execution/gaps/invalid
  pose/alerts/linkloss. N16 prior mean40.662; CAN cadence also changed, not isolated
  A/B. Loop max61.614ms remains; no absolute50ms or road/eGPUhardware guarantee.
  DATA4GBfree. FullCI4Bluetooth import failures match pre-model895905 baseline.
  Light2 remains selected/running; no additional reboot after resume.


- On 2026-11-05, owner requests MKS CANable 2.0 support alongside PEAK and S3,
  first-ready output selection, and beginner PC/Jetson firmware/photo guides.
  Standard G431 board flashed/readback-verified carrot-b1-slcan-2; exact image
  aa59e9f7733d3398537d1a7d7c07cdd5e17edc91ac689fd7e0bd738dad03cd26.
  Fix upstream silent-open override, disable automatic retries, clear pending TX
  on close, and report actual sequence/TXBTO/protocol-error/cancellation results.
  Host retries only confirmed no-error cancellations within 15ms/eight attempts.
  Native Park test: left/right each exactly three flashes, comma and 0x413 agree;
  13 completed TX frames, no opposite lamp. No long-duration driving proof.
  Shared comma lease selects first ready S3/USB, retains working owner, expires
  old commands before failover; enrollment alone never reserves S3 priority.
  Native ownership/SLCAN21 pass, desktop88 pass/7 native-only skips; staged
  production discovery receives matching CAN without sending. Installer backs up
  full internal flash then programs/readback-compares; never writes options/OTP.
  Standard MKS V2.0 only; Pro/V1/other MCU unverified. Windows physical DFU flash
  untested. User explicitly authorizes KO/EN photo guides, Wiki and release kits.
  See docs/user/ko/indicator-adapters.md and tools/jetlink/canable/README.md.
  Live installation exposed bridge status cadence (1Hz inference/2s idle) versus
  the new 500ms lease: source restarted repeatedly despite healthy CAN. Request
  telemetry on each inference with an indicator channel, poll idle at200ms and
  keep local receive timeout100ms; retain 500ms stale revocation. Production-loop
  cadence regressions3pass. No firmware change is needed for this correction.
  Public release carrot-canable-v2 and clickable KO/EN Wiki adapter pages are
  published; five downloaded assets hash-match, public photo/link navigation and
  mobile offline guide checked. Windows GUI/no-device checks exercised; no PC DFU
  hardware attached. Park-guarded comma GitPull/reboot installed f8e02ee19d; avoid
  only killing Python child processes after source changes because manager
  preimports their modules. Concurrent owner-authorized Light2 work rebooted
  both devices; preserve its selection. Final native observation: CANable owns
  all391 samples across20s, same lease token, fresh CAN/ready/no error. Jetson
  then runs Light2 source7c6be06a5b (includes CANable), not the earlier c70 pin.
  This final check is passive; the earlier direct Park left/right test remains
  the physical lamp proof, not a new end-to-end Bluetooth-button test.

- On 2026-11-05, owner requests exact g1 handoff rejection on screen and logs.
  Add adb-handoff reason codes and bounded observations for first failed guard,
  pre-write recheck, locks and unbind IO. Setup always invokes the existing
  permission-checking helper for g1, including missing/unsafe marker diagnostics.
  Shell status/stderr and daemon errors carry the cause to Carrot Web KO/EN;
  label becomes comma USB setup blocked. Automatic NCM fallback retains the
  cause at the start of its bounded error. Default opt-in/offroad/identity and
  ownership checks still govern release. No marker enrollment/live device writes.
  See docs/jetlink_konik_usb_recognition_20261023.md diagnostic table.

- On 2026-11-05, owner requests review/integration of PR570/571. PR570 final
  5f6712c422 doubles Ray command increment above neutral264/497; cap0.70 maps
  795/1572 with matching explicit Panda bounds. Raw slew increases too.
  Eligibility/sensor calibration retain prior definitions; contributor reports
  Ray operation, no local physical acceleration proof. PR571980f2f9413 selects
  temporary geocoding; supplement with RAM-only active destination, DONT_LOG,
  manager-start/offroad cleanup and CLI replacement. Fix arrival cleanup omission
  (original production method fails regression); local221vehicle+29nav pass.
  Ordinary GitPull/restart includes Panda rebuild. No live writes/CAN/reboot.


- On 2026-11-04, owner requests USB wrap correction and curve replay comparison.
  Backport tinygrad42ea17d1 cast-zero USB memset rule before loading only exact
  d39227/cb9bf2cf Light runtime; older N16/Flip ranged-store paths untouched.
  New Light AMD warp cache tag; validation receipts hash hooks. No model/runtime
  replacement or claimed hardware cure. 26hash-checked rlogs346631805B give
  30284model/30276usable/25243moving frames; ALL lack yawStd/raw predictions.
  Current ceiling vs ssh f3bf59fd negative-cap rates6.92/7.01%; assumed sigma
  .03rad/s gives11.29/11.87, NOT measured uncertainty or braking. Corpus includes
  retiredMD4798frames and JoiningModel without exact recorded external identity.
  Some near-straight extra limits and nonmonotonic tighter-curve gate found.
  Live curve policy unchanged; publish existing orientationRate stds for future
  logs only. Desktop128 plus pinned matcher pass; eGPU41834213643 passes505+57,
  native old3/2skip and Light5 plusWeb. Jetson41834213685 passes5+2330/56skip
  and supporting suites/Windows; docs pass. Physical USB wrap untested.
  No live writes/CAN/Jetson bundle. See docs/usb_wrap_curve_comparison_20261104.md.


- On 2026-11-04, owner reports unintended steering with AutoEngage0 after the
  Nov3 isolated stock MAIN change. Confirmed source chain OEM MainMode_ACC ->
  main_enabled -> cruiseState.available rising -> VCruiseCarrot latEnabled ->
  AlwaysLateral. Nov3 packet tests missed this driver-intent feedback path.
  CameraSCC+openpilotLong now excludes OEM MAIN feedback from driver's main state;
  AutoEngage init and physical MAIN/RES/SET still own that state. LFA off survives
  OEM transitions. Generic cruise/controller/Panda and stock-long paths unchanged.
  Production helper+full cruise+lateral-gate regression old7fail/2pass, new9pass;
  combined368 desktop pass. UTF8 required for pre-existing VW metadata reads on
  Windows. No live vehicle writes or individual complaint log validation.
  GitPull/comma restart. See docs/ev5_cluster_corner_display.md correction.


- On 2026-11-03, owner requests PR569 Comma Pedal review/integration with emphasis
  on unsupported vehicles. Merge head01b8bf5d into currentWip36fbbbae, preserving
  CameraSCC MAIN fix. DefaultOFF, explicit RayEV+CC_ONLY classic/nonlegacy/noncamera
  profile,0x201/DLC6 presence and noSCC fingerprint required. OEM ready/engaged,
  stale/missing status, pedal faults, driver/brake override block positive output.
  2568-case before/after CP matrix has2566 identical including24 existingerrors;
  only2 intended RayON/devicepresent cases differ. Desktop438 pass; native pedal
  safety/profile-switch and Python/Cython checks added to SignalCI. Contributor
  limited-acceleration symptom remains unresolved; no vehicle/settings/CAN work.
  Normal GitPull/reboot includes Panda rebuild/signature verification. See
  docs/comma_pedal.md; private comparison artifacts under .analysis.


- On 2026-11-03, EV5 corner-display review finds eight full logs and the earlier
  native ALT2 fix intact. Recent38/45 Carrot disabled; AutoEngage0 alone is not
  the cause. 38 stock LFA/SCC overlap enables HDA,45 overlap still HDA0; automatic
  LFA emissions fail to elicit activation before physical input. Owner requests
  isolated stock SCC MAIN while disengaged. CameraSCC+openpilotLong+cornerON,
  stock SCC/LFA present, valid CAN, Drive, finite >3m/s and no brake/hold/park
  permit existing ALT2/legacy MAIN pulses; physical input wins. MAIN-on stops
  retry, SET/resume retain CC.enabled. Existing control-side SCC/Panda unchanged.
  258 desktop packet/entry tests and25 Wiki pass; native ALT2 added to Signal CI.
  No live CAN/install/reboot or physical cure claim. Git Pull/comma restart.
  See docs/ev5_cluster_corner_display.md; raw evidence private.


- On 2026-11-03, owner requests comma0c40995 low-speed curvature review/adoption.
  Port exact action-head denominator floor1.0->2.5m/s in modeld. Shared eGPU/Jetson
  N16/Flip/Light action conversion is affected below9km/h above existing0.3m/s
  hold; plan-only conversion, longitudinal outputs and smoothing remain intact.
  Same-input attenuation can reduce low-speed overcorrection but also reduces
  tight-turn curvature. No physical oscillation/road cure or timing claim.
  Production-function regression76 checks (old24fail/52pass, new76pass), expanded
  model/runtime/link suites140pass/5skip. Add regression to eGPU CI. Normal
  carrot-wip GitPull/comma restart; no model download, Jetson bundle or live writes.

- On 2026-11-03, owner requests morning TBT dropout/manual torque+approach review
  and configurable right ATC distance. Ten full rlogs137168022B hash-matched,
  11800frames/03a28b256c. Three pre-turn aborts are receiver driver_override with
  no recorded completed-send ACK, not30deg completion. Receiver state conflates
  payload change/stale400ms/expiry. Comma B1 neutral repeats200ms after tap-like
  signals, receiver cause unresolved. Owner cannot power Jetson now, code first.
  Normal turn return becomes15deg after30deg steer/20deg heading entry. Driver
  cancellation after30deg steer requires pressed opposite torque and opposite
  angle strictly past0 whilemoving. Preserve journey across receiver override.
  Only previously exact-ACK+lamp-confirmed TBT holds continue through fresh
  override/ready/waiting, never initial-unacked hold or override retry. Initial
  three failures NOT cured. Source-loop8cases and local832/2skip,Wiki25 pass.
  RightLaneChange parameter becomesINT metres0..500/step50/default0; legacy1
  migrates250, runtime backup compatibility, oldmode4 remains retryable.
  Prior12755frame replay20 requests, morning7/6lamp starts median0.284s. Strong
  torque350+0.5s trial advances morningone0.204s, priornone; stronger confirmation
  addsnothing. Unconditional0.5s adds roadside candidate. Manual timing unchanged.
  No vehicle writes/CAN/reboot/bundle. GitPull/comma restart. See
  docs/indicator_morning_review_20261103.md. Raw evidence private.
  Source1196a59d34 published. Native41535582601 1285/40skip/362subtests;
  Jetson41535583787 2329/56skip+232/62/94/119/11/11 andWindows pass. eGPU/docs
  pass. Localweb52+30 pass after oldtoggle expectation update. Wiki c815bd5
  twelve pages reviewed/hash-matched.


- On 2026-11-02, owner separates prior manual-attempt replay from lunch long-turn
  review, then requests TBT wheel-return<=30deg completion.10hash-matched lunch
  rlogs127897928B on4a555c75b8: returnseg3 leftlamp22.512..37.002s/14.49s;
  slow departure and old+30m/10deg-settle hold explain delay. Actual selected
  steer>30 AND headingrotation>=20 then moving>=1km/h/wheelabs<=30 ends hold
  immediately; approach/stop, distance fallback and300s limit preserved. Fresh
  same-side nextcue now queues separately; completion hands over with sameID,
  no duplicate tap.5phase source replay36.026..36.066->28.196..28.236s,7.80..7.85s
  earlier request end, NOT measured new lamp extinction. Desktop710/2skip.
  Prior12755frame manual replay:0.5s/cap1.4 advances6/20 by0.046..0.298s but
  adds1candidate near parked roadside; tire-before-line notproved. Opposite
  torque can occur while still approaching; torque+0.05mretreat trial improves
  oneend55ms. Manual tuning stays OFFLINE/unchanged. No live writes/CAN/reboot
  or Jetson bundle; normal GitPull/comma restart. See
  docs/indicator_timing_review_20261102.md; raw evidence private.
  Published08f99d4e41; CI41452434830 passes2224/56skip plus232/62/94/119/11/11
  andWindows; first41451133382 stalled HUD/cancelled after same-source pass.
  Fullbuild41451133200,eGPU/docs pass; Wiki d06cf2d three pages hash-verified.


- On 2026-11-01, owner approves latest-drive manual-indicator response fixes.
  Eleven hash-matched full rlogs/147479258B/12755model frames:20manual requests,
  15lamp-feedback starts, median0.206s request-to-lamp; detector delay dominates.
  Add0.3s approach projection capped0.3m (threshold<=1.2m), keeping intent,
  actual0.15m movement, paired geometry,30km/h/white-left/edge-right gates.
  Comma-only successful-send local echo context binds ID/time/direction/counts,
  <150ms fresh/<600ms start/<250ms pulse,3/4counter edges for interleaved stock
  neutral; opposite/latched/receiver-driver override preserved. Same-direction
  physical input within short echo interval remains ambiguous, not perfectly
  attributable. Remember early lamp<750ms but require exact completed-sendACK
  before hold. Replay20->20,14earlier median0.298s/max0.760s; context-supplied
  cancellation replay13cancelled->geometry/return, not closed-loop road proof.
  Desktop700pass/2skip; no receiver/CAN/Panda/ATC/TBT/BT/steering/model changes,
  no new Jetson bundle or live writes. Normal GitPull/comma restart.
  Source6054829dc8 published. Signal41273870185 1277/40skip/362subtests;
  Jetson41273870206 2214/56skip+232/62/94/119/11/11 andWindows pass.
  eGPU/docs pass; Wiki7589726->c8a0cf2 ninepages reviewed/current.
  See docs/manual_indicator_response_20261101.md; raw evidence private.


- On 2026-11-01, owner requests C3/C4/USB HUD automatic-indicator reasons and
  preparation. Shared read-only badge distinguishes prepare/request/activation
  history/current CAN lamp flags and two-second termination. MetaData33/34 are
  display-only candidates; source5Hz shm, bounded existing HUD metadata, 0.6s
  expiry and no repeated-clock renewal. No control/CAN/model policy changed.
  Local679pass/2skip plus29 C3 HUD checks and rendered examples verified.
  Native Signal41267728745/Jetson41267728721 and eGPU/docs pass. Signed N16
  5fd3d09fa4/Flip18de2568b0/Lightcda6a9f2bb bundles1167files each, signatures
  and HTTPS hashes verified. Catalog/model identities unchanged; MD remains retired. No live writes/reboot/CAN/road claim. See docs/indicator_display_20261101.md.

- On 2026-11-01, owner approves indicator reconstruction with two default-OFF
  ModelDesireIndicator/ModelPathIndicator options, manual target-confidence10%
  episode anchor, and TBT wheel-distance +30m holding. Path uses curved same-x
  boundaries/relative control curvature, repeated observations and origin isolation.
  Same-direction origins retain request ID; source journals before CAN and modeld
  masks lamp/stalk feedback. 250m minimum10km/h; below30 starts wait for modeld
  mask acknowledgement and remain display-only through acceleration; steering
  minimum30 unchanged. TBT opposite cancellation requires driver torque+opposite
  angle+measured reverse heading, NOT angle-zero crossing. Existing ATC FSM stays.
  Four full-log replay: model right51.313s/manual right53.541s/left2.364s candidates;
  geometry ends53.513/54.143/3.513. Consecutiveleft source33.1..53.2s maintained.
  These are recorded-input decisions, not physical lamp/road acceptance.577desktop,
  Wiki25 pass; source077211fe21 published. Signal41265772848 native1277/40skip/
  362subtests; Jetson41265772883 broad2174/56skip plus232/62/94/119/11/11 and
  Windows pass. eGPU/docs/Wiki CI pass; Wiki15 affected pages current/hash verified.
  No live writes/CAN/reboot/Jetson bundle.
  See docs/indicator_reconstruction_20261101.md. Raw evidence private.


- On 2026-11-01, owner requests880b40e1 review/integration plus attached Flip
  f0667cf6/c7c586 load failure. Adopt upstream captured input/output copies only
  for exact d39227 runtime cb9bf2cf (Light speed); keep N16/Flip paired artifacts,
  internalCD210/DM/TRT and recurrence/recovery. Attached serialized flush_tlb
  10000ms ACK0!=1 fails GPU mapping before inference, not proof bad weights.
  Fix load/boot-validation misclassification and old-boot matching-hash retry;
  retain checks, startup smoke, bounded attempts, health/ownership and deadlines.
  No physical cause/latency/cure claim, no live writes or Jetson bundle. Desktop
  287pass; eGPU41265046121 passes427+57/oldnative3+1skip/newnative4 andWeb.
  Jetson41265046147 broad2137/56skip and supporting suites/Windows pass.
  UpstreamPR39187 attributes35% non-JIT slowdown; no localGPU speedup claim.
  See docs/egpu_jit_copy_tlb_review_20261101.md.


- On 2026-11-01, owner replaces manual-indicator adjacent-lane gate with left
  centre-line classification and right road-edge distance only. Left retains
  fresh250ms known-white OEM marking; right requires finite edge-minus-target
  boundary>=2.5m at0/4/8, no colour/outer-line/width/std gate. Intent/target-line
  confidence/geometry/ownership/steering isolation unchanged. Uploaded three full
  rlogs42059119B/videos hash-verified: actual7e88/manualON has0requests; new replay
  gives left atseg7+2.364s, rightseg6 still blocked by target-confidence1s memory.
  Seg4 hold reset correlates carrotMan350ms gap; nextleft cue duringlatInactive
  consumed/no restart. Turn/model-probability behavior NOT changed or cured.
  Desktop540/Wiki25 pass; no live writes/CAN/road acceptance, no Jetson bundle.
  See docs/manual_indicator_directional_gates_20261101.md; raw evidence private.

- Later on 2026-10-31, EV6 nine full logs/110415270B hash-matched confirm same
  Light speed33ba/mici USB AMD. Cameras10800each consecutive; ordinary34skips/
  odo34invalid -> pose49inputs-invalid, sensors/posenetalltrue. Segment9 at
  09:11:52KST eGPU150ms response timeout falls back internal; published model
  gap667.913ms/13missing IDs includes handling, not GPUcompute. Segments10-13
  internal only/no poseerrors, NOT healthy Light speed. EGPU meanloop50.268ms,
  infer45.760/upload20.068/checkpoint3.983. Matching NAS automaticcapture has
  worker output_read123.169ms/pipe_wait; marker also covers validation/checkpoint
  so exact stall stage unproven. USB5000active/no incident disconnect in excerpt.
  No process restart/thermal/sensor rejection, no tinygrad causal A/B. Report-only;
  same-device matched-package comparison plus finer failure stages needed.
  See docs/light_speed_locationd_review_20261031.md; raw/private/no live writes.


- On 2026-10-31, supplied Oct30/10bf0a56 partial rlog confirms Light speed
  33ba0928 on mici USB AMD, NOT Jetson. Consecutive cameras549 each; model19
  one-frame skips/odometry19invalid -> livePose44inputs-invalid, sensors/posenet
  allhealthy; calibration5invalid envelopes extend five episodes. Alert24.691s
  includes persistence/pre-segment onset. Mean loop51.723ms vs50ms, inference
  47.130, upload19.965/checkpoint3.950; no process restart/thermal/sensor rejection.
  PR39184 reverts0152 Chestnut plus tinygrad; existing Flip Flop already retains
  f0667cf6+02e698. No global revert needed; do not mix Light33ba with old runtime.
  No causal tinygrad A/B or proven cure; report-only, no runtime/selection/device
  changes. JetsonONNX/TRT unaffected by revert; hardware validation needs power.
  See docs/light_speed_locationd_review_20261031.md; raw evidence stays private.


- On 2026-10-31, owner requests recent-intent manual indication and blocking centre
  lines/road edges/unknown adjacent lanes. Manual-only episode retains confirmed
  torque1.5s/4s max through release/countersteer while approaching; stop0.3s/retreat
  0.15m/lost lane cancels. Exact OEM lane timestamp additiveCarState112; <=250ms,
  white known type plus model outer line/2.5..4.8m width/edge clearance required.
  Source rechecks lane, no second pressed-torque requirement. Keep3s/dark1s/mask12s;
  ATC/250m/BT/steering/CAN/receiver unchanged. Prior three recorded manual requests
  all OEM yellow21 and outer confidence<0.5, intentionally blocked by new policy.
  Desktop557+50+2 pass; native publication checks included. No physical acceptance,
  vehicle writes or host bundle. Process.latest event-loss issue remains separate.
  See docs/manual_indicator_recent_intent_20261031.md.


- On 2026-10-31, owner approves log-only manual boundary observation. Separate
  modeld BoundaryObserver on existing Ioniq5PE/manual-option ON; no lamp/desire/
  Params/CAN/USB writes. Recent torque intent1.5s/4s episode, geometric approach,
  provisional0.9m half-width, hypothetical crossing and retreat/failure reasons;
  bounded1Hz/8events, exceptions isolated. Existing indicator remains unchanged.
  Desktop27 observation/integration +695 prior pass/26native excluded. Private117f
  replay14263frames:36candidates,19confidence/17width rejects,0predictions,0legacy
  detector state differences. NOT improved detection/intent or physical validation.
  PC callback-only mean6.815us/P9918.5us/max224.9us, no hardware timing claim.
  Normal GitPull/comma restart, no Jetson bundle/live writes. See
  docs/manual_boundary_observation_20261031.md; next-drive/video evaluation pending.

- On 2026-10-31, owner requests turn reliability/straight-through cancellation.
  Comma source allows fresh stopped-D cue with lateral permission; one receiver-
  accepted/unlit recovery, no rejected-send/cancel retry; pending opposite cue<=3s
  starts only after physical completion. Optional current TBT point + raw vehicle
  GPS passage supplements completion and confirms straight-pass cancellation;
  accuracy/freshness/jump/heading guards, no snapped/phone position or cue replay.
  Fresh explicit navigation-ended/off-route cancels. Existing CAN/receiver/steering,
  manual boundary and radar admission unchanged. Model-path departure mandatory
  gate rejected pending evidence. Desktop695+28 pass/26native excluded; 14262-frame
  private117f replay0differences,0usable newGPS/TBT anchors (not road validation).
  No live write/CAN/reboot; normal GitPull/comma restart, no Jetson bundle.
  See docs/turn_indicator_tracking_20261031.md.

- On 2026-10-30, owner requests Light speed PR39173 as an eGPU/Jetson
  choice and review of0152aab4. Add catalog light-speed, exact c7cbe5de PKL
  SHA33ba0928/790445184B and official ONNX6274eb4a/792305602B, checkpoint
  f22b8b34/16384, noNOO. Apply0152's d39227be tinygrad only to this isolated
  runtime; keep N16 default, Flip/retiredMD identities and internalCD210/DM.
  FinalPR retains aliased state feedback; no intermediate ping-pong import.
  Signed hostd66d445b05/64838820B,1152committed payloads and all HTTPS hashes
  verified. Normal commaGitPull/selection/BOTHreboots; firstJetson engine build.
  Desktop260pass/2Linuxskip, focused54overlap,Web17; LinuxeGPU40996730817
  native old/new runtime3each pass; Jetson40996730849 broad2028/56skip plus
  supporting232/62/94/119/11/11 andWindows pass. No vehicle write, selection,
  restart,CAN or physical inference/road validation. Jetson power needed only
  for actual download/build/load/inference. See docs/light_speed_model_20261030.md.


- Later on 2026-10-30, manual boundary indicator retry becomes3s plus1s valid
  continuous lamp extinction and fresh driver/geometry admission. This supersedes
  the former12s retry, NOT the12s owned-lamp automatic-steering isolation. Quick
  opposite requests retain both origin masks and persist them across restarts.
  No timer replay, CAN/receiver change or live writes. Desktop685 pass/26native
  excluded. Git Pull/comma restart; no Jetson bundle. See
  docs/indicator_drive_review_20261030.md.

- Later on 2026-10-30, owner explicitly changes the 250m add-on rear gate to
  OEM BSD only. This supersedes the corner-distance20m/24.9/25.0 veto for that
  add-on. Keep BSD freshness/validity and all ordinary lane/driver admission.
  Historical logs before this change retain the old combined TBT field semantics.
  Owner adds front gap5m plus3s vRel projection: current/projected >=5m on
  full right-front radar list (leadRight alone excludes<=5m). Fresh radarState,
  hardware availability/errors enforced; no new steering request. Desktop679
  plus53BSD/schema pass,26native excluded. Raw segment10 replay requests20.603s
  at228m with32.212m/current38.812m/projected gap; no physical acceptance claim.

- On 2026-10-30, owner reports missing 250m/manual/left indicators on the latest
  drive. Twelve hash-verified rlogs show right-fork TBT4 excluded by TBT2-only
  admission, then 25.0m special rear values blocking despite clear BSD. Preserve
  that unknown-distance veto. Admit TBT2/4 and matching right preparation;
  pre-request steering resets confirmation, owned-request cancellation stays.
  Manual indicator now ignores ATC/navigation preparation and model desire
  probabilities; executing lane changes/output ownership remain reserved.
  Track crossed-boundary confidence for <=1s with continuous two-boundary
  geometry, torque, gap/jump and own-lamp isolation gates. Recorded14262-frame
  detector replay0->2 candidates, NOT physical acceptance. Left auto sends
  completed but lamps unconfirmed; later stalk presses confirmed. No CAN retry
  or inactive-control bypass, no vehicle writes/reboot. Desktop499/26native
  excluded. See docs/indicator_drive_review_20261030.md; raw evidence private.


- Later again on 2026-10-30, owner clarifies manual driver-lane indication is
  independent of ATC and explicitly requests restoring it. Restore default-OFF
  ManualLaneChangeIndicator only; keep 3be19f6332 ATC audio/TBT unchanged.
  Ioniq5PE+JetsonUSB2CAN/AutoBlinker1/2; no ATC/TBT/distance prerequisite,
  driver-directed boundary approach only, no steering desire. Own-lamp journal/
  12s+extinction isolation retained. Startup without owned journal now only
  delays detections, never masks ordinary lamps. Desktop482/26native excluded,
  Wiki25; enabled-feature morning replay14558frames matches pre-merge Wip on
  all LC/desire/arming/ATC fields. Physical detection/lamps unvalidated; no
  vehicle writes/reboot/CAN/model bundle. See
  docs/manual_lane_indicator_restore_20261030.md. Do not remove this option
  when changing/restoring ATC or the separate250m add-on.


- Later on 2026-10-30, owner requires restoring existing ATC and retaining only
  the separate250m physical-right-indicator add-on. This supersedes bd1ea4eb00's
  manual-boundary trial/audio expansion: remove option/executing paths, restore
  helper/modeld/source/audio to f5e4f8b8a1. Helper/audio match8f17e43d77^ exactly.
  Keep unused schema ordinals reserved, existing ATC gates and independent250m
  helper with matching-right-preparation coexistence. Pre-merge f29102fa83 vs
  current disabled-trial replay14558frames gives0 differences in LCstate/direction/
  desire/arming/ATCstate. Older code also fails to start the reported windows;
  code restoration is NOT proof of road cure or audio-only failure. No vehicle
  write/reboot/CAN/model/runtime change. Desktop450pass/26native excluded, Wiki25.
  See docs/atc_restore_20261030.md; previous review is historical/superseded.


- On 2026-10-30, owner separates existing ATC preparation/announcement from the
  250m right-indicator add-on and requests driver-boundary indication without
  automatic steering. Morning full-rlog replay14558frames finds fork audio/ready
  at06:46:53/06:49:04, but ATC-right preparation06:53:12 lacks audio. Add exact
  ATC-left/right prepare transitions; preserve actual lane/edge/side-object gates.
  Permit250m trigger during matching ATC-right preparation only; old/new recorded
  replay both0requests, so no road cure claim. Separate ManualLaneChangeIndicator
  defaultOFF/Ioniq5PE+JetsonUSB2CAN only: sustained driver torque/current reliable
  boundaries, no activeATC, one existing tap. Own-lamp/stalk feedback isolated
  before publication, minimum12s plus extinction; journal-before-send/restart
  recovery, no stale replay/hold/SPAS. Actual lamps/detection unvalidated.
  Desktop480pass/26native excluded, Wiki25pass; LinuxSignal40968732540
  1277pass/40skip and Jetson40968732767 1810pass/56skip plus supporting suites
  and Windows pass. Sourcebd1ea4eb00 published; Wiki a25d12c synchronized.
  No live device writes/CAN/reboot; normal Wip Git Pull/comma restart, no host
  bundle/model change. See docs/atc_boundary_indicator_review_20261030.md.


- On 2026-10-29, owner separates fixed250m TBT right-indicator helper from
  AutoTurnControl4 into default-OFF AutoTurnControlRightLaneChange under ATC
  details. Add-on only with base ATC1/2; existing ATC0..3 meanings retained.
  Manager startup migrates retired4 to1 plus add-on ON (preserve an explicit
  add-on value), before defaults; no newly enabled speed control. Existing
  ATC turn/lane cues preempt an owned TBT indication. USB2CAN profile, rear/BSD,
  manual/torque/freshness gates and maneuver controller remain unchanged.
  Desktop187 indicator/migration and47 catalog checks,25 Wiki checks pass;
  no live vehicle installation, CAN transmission or road acceptance in this task.
  Normal comma Git Pull/restart delivery; Jetson runtime/model unchanged.

- On 2026-10-27, complete NAV/blink history merged into Wip (2f94a4e0c9,
  3c025cb4f5; docs29fd046a4b), preserving Wip Bosch source/replay byte-for-byte.
  Resolve duplicate auto-merged helper/diagnostic blocks; pin PEAK source LF bytes.
  Normal vehicle branch switch/Git Pull/reboot installs29fd046a4b; native build
  and fresh UI/manager/Panda confirm real offroad/noOutput, ignition/controls false.
  N16 and AutoTurn1/AutoBlinker2/torque0/SPAS0/test0 preserved; no mode4 activation,
  CAN actuation, Jetson runtime change or road acceptance. Both retired remote
  branches carrot-nav and carrot-nav-blink deleted with exact-tip leases after
  ancestor and vehicle checks. Do not recreate them. Local historic worktrees remain.
  CI40466713745 passes1728/56skip+232/62/94/119/11/11 and Windows; signal
  40466713799 passes1275/40skip/362subtests; eGPU/native/startup checks pass.
  NAS automatic updater SOURCE3c025cb4f5 and actual1196-frame served replay hash
  verified; Wiki068c7f6 published manual regions, auto-sync40467192717 passes.
  Details:docs/carrot_wip_consolidation_20261027.md. Raw evidence private.

- On 2026-10-27, owner authorizes full carrot-nav/carrot-nav-blink integration
  into carrot-wip, vehicle migration, and deletion of BOTH retired remote branches
  after preservation. This supersedes earlier branch-only publication restrictions.
  Preserve Wip Bosch receiver/replay integration; adopt curated N16/Flip Flop
  catalog, fixed CD210, NAV/Jetson optimizations and indicator/DM changes.
  TBT mode4 remains opt-in; no automatic setting activation or live CAN test.
  Consolidation report: docs/carrot_wip_consolidation_20261027.md.

- On 2026-10-27, owner narrows proposed TBT right-lane automation to a physical
  right-indicator trigger only. Do NOT change manual/BT lane-change admission or
  emit a separate LANECHANGE command. Speed condition AND fixed250m before right
  TBT, until turn desire starts; NOT speed+250m. Earlier shared SideState/DesireHelper
  modifications were restored to HEAD. Working-tree trial AutoTurnControl4 uses
  blink_tbt through existing USB2CAN indicator policy (AutoBlinkerControl2 and
  LaneChangeNeedTorque0), existing minimum speed, actual right lane/BSD plus fresh
  corner20m gate. Saturated24.9/special25/hidden/stale block; no detection is not
  free-space proof. Additive CarState TBT-only observations; old controls unchanged.
  Complete/lamps-off/2s/1s reconfirm before repeat; steering/input failure cancels.
  Unpublished/uninstalled; no physical CAN, road acceptance or safety claim.

- On 2026-10-27, owner requests previous evening/morning blinker drive review,
  relighting and joongyu01 forced-crossing review.29 hash-matched rlogs360947687B,
  actual drives0071e533a4/mode2/AlwaysLateral1/SPAS0. Evening stop held normally.
  Morning~06:55:18 lamp off follows premature physical completion while same
  left turn17m ahead; outgoing1EA clears first. Ordered replay end391.456->404.702s
  with same cue. Add nav-distance completion gate. Separate~06:57:28 right lamp
  extinguishes before standstill; no acknowledged external/1EAhold, exact receiver
  abort unlogged/unresolved. USB2CAN-only one relight after1.5s continuous both-off,
  only confirmed owned ATC turn/freshack/no cancel; original300s expiry, newID/newACK,
  no initial-start/manual/lane retries. Comma sampled state diagnostics<=5Hz,
  tokens excluded/no extra USB fields.123desktop,lint/docs pass;CI40430803117
  Linux1648/56skip+232/62/94/119/11/11 and Windows pass. Publish9779819859 only
  carrot-nav-blink; vehicle remainscd80fae432, no install/restart/actuation. Normal
  comma GitPull/restart; host/model unchanged. Jetson journal LAN timed out.
  Upstream40aa6abd50 D>30km/h lamp-off crossing geometry trigger independent of
  engagement/torque, contributor false positives7+3; retains unacknowledged APRK
  pause/100Hz competingSPAS. Not imported. Panda symptom counters stable; large
  existing canState0 total10004410 already at route start, not a new blinker fault.
  Details:docs/blinker_drive_review_20261027.md; raw logs private. Physical lamp
  recovery and unconfirmed-start failure remain unproven; do not claim full cure.


- On 2026-10-27, owner retires MD v3 and requests DM pause for SoftHold,
  signal stop and stopped lead, plus vehicle install/reboot. Only N16 Nav and
  Flip Flop selectable; retired metadata retained for exact unused PKL cleanup.
  Available Flip ONNX protected even if N16 selected; retired alias queue cleared.
  CORRECTION: official MD ONNX at same1365126a/12864 path was overwritten:
  Oct16 792542056B/SHA1cfd2c45 vs Oct24 768750198B/SHA35976b11. Prior identical
  ONNX claim was wrong; our old MD alias pointed to replacement. No weights/
  graph equivalence proved. User removed MD rather than restoring historical ONNX.
  Existing SoftHold pause extended to fresh active long stopping/target<0.1,
  full standstill/raw+filtered<0.1,D/low,no gas: red e2eStopped or valid near
  primary lead abs(vLead)<0.1,dRel<=40.250ms freshness; departure/green/lead
  movement/stale resumes next cycle. Camera stays running, policy/lockout state
  frozen, no Params reset.253desktop overlapping,3web;CI40412207582 monitoring232,
  broad1634/56skip plus62/94/119/11/11,Windows passes. Normal GitPull/reboot
  cd80fae432 physically installed, bootIDchanged, actual web2choices and MD409.
  Fresh offroad/device startedfalse/Panda ignitionfalse/noOutput; N16 selection
  unchanged,DMenabled/sessiondisablefalse,snapshotfalse,SPASfalse/test0/mode2.
  MD PKL already absent,Flip cache retained; no Jetson runtime/model change.
  No live signal/lead-stop or road acceptance claim. Details:
  docs/dm_soft_hold_pause_20261013.md; docs/external_model_catalog_20261026.md.


- On 2026-10-26, owner requests urgent joongyu01 lever test, then immediate
  USB2CAN restoration if failure/errors. Pin712cef9a adds0x3C1 counter+1/CRC,
  not originalSPAS; do not import competing100HzSPAS. Parked17/18 source and
  Panda exact-payload/CRC/freshP/driver-change/gap/10s/cooldown guards published
  0071e533a4;135desktop,CI40332262548 native1275/40skip/362subtests. Normal
  GitPull/reboot and actualH7signature verified. Left17 queues178identical
  85c0004000000000 frames over9.974s, noUDS/SPAS; timerquantization gives17.75Hz,
  NOT exact upstreamframe%5/20Hz. Error totals0/2/0 unchanged,TXblocked0,
  no carState/raw413 lamp-on. No right/repeat or success claim. User-requested
  fallback DONE: CanfdBlinkerControl0/trial0,mode2 preserved, normalreboot;
  CP/Panda SPASflagabsent,param157, snapshotfalse/onroad/P/inactive. Comma
  nonspas blink_source and Jetson blink_can restored; can1 UP500k LISTEN-ONLY
  idle,TX/RXerrors0,drops48unchanged. Panda totals0/0/0,no warning/rejection.
  N16sameSHA01effc67 active/ready,host0d4947499931 unchanged. No postrestore
  physical lamp test/road claim. Details:docs/canfd_spas_blinkers_20261026.md.


- On 2026-10-26, owner explicitly demands supplied patch fidelity. Added parked
  tests15/16: actual CarController.frame/native create_spas_messages,021003,
  fiveframes later03288301,frame%2 SPAS/100tester,021001cancel; noACK/quiet gate.
  Independent f8448120+04dd4119 method/nativepackers match all packets over six
  1100frame left/right/start-offset/cancel/restart comparisons.127desktop;
  CI40329253439 native1241/40skip/362subtests. Outside-wire P/zero/inactive/
  driver/CAN guards,10s bound/30s cooldown; Panda exact suppressedcommand only
  under parked lease, payload/CRC/counter/rate preserved, defaultrestore onabort.
  Normal driving ACK path unchanged; original parked mode PE only. Normal
  Git Pull/reboot5a3889e6bd and newPandaH7 signature verified, N16 unchanged.
  Actualtest15 after6s stablepreflight:1003at1.0853,288301at1.1440,10SPASpairs
  counters0..9 at1.1636..1.3396,mean19.563ms,firstleftdb65...60 exact supplied.
  Stocklogical0continues10/9frames afterdisable. NoPandaTXblock, noobserved7b9.
  Physical2(logicalECAN0) errors0->22/bit1Error, source/observercancel,1001at1.3613.
  No lampfeedback; 10s NOT reached, no right/repeat. This time actual original
  packet sequence was exercised until guard abort; do not call it ACK-blocked,
  successful wireTX, sustainedhold success or proof contributor report false.
  Passive60s errors1/0/22stable/counters0/no warning or rejection; N16/link/HUD
  60/60,mean40.742/max46.878ms. Observed one model/odom/wide framegap, notall
  consecutive; posehealthy. Test0/mode2/P/inactive/snapshotfalse restored.
  Details: docs/canfd_spas_blinkers_20261026.md. Raw private.


- On 2026-10-26, owner requests SPAS-only holding if existing0x1EA hold fails.
  Fresh-stock200ms start/hold sends hold9.856s but onlyoneflash; overlap-capable
  500ms cap ends before lamp acknowledgement, so actual overlap NOT achieved.
  SPAS-only10s test13 on normal49512be286/PandaH7 verified:14queuedpairs then
  physical2 error0->13/data bit1Error/TX99 warning; observer cancels at1.680s,
  ~0.68s afterrequest. Lamp feedback brieflyon, nohold/noUDS/noTXrejection.
  No right/repeat trial; sustained10s FAILED to complete. Passive60s errors13
  stable/counters0/no warnings,1200validconsecutive model/DM/road/odom/pose,
  wide1201,mean40.805/max47.500ms,link/HUD60/60,NAVabsent. Test0 restored.
  Physical health indices differ from logical CAN: harnessflipped means
  canState2 is logicalECAN0; earlier bus2-vsbus0 inference is RETRACTED.
  Owner challenges patch attribution: original021003->03288301after50ms,
  noACK,frame%2/50Hz,packer counter0; our ACK/quiet path and UDS-free direct
  tests DIFFER. Original faithful vehicle validation is still NOT DONE;
  do not claim contributor patch failed or momentary light is sustained success.
  Added local source CAN-health abort tests113pass, publication/activation below.
  Curated model UI49512be286 published/installed, combo autosaves only;
  delete/restore API409, N16 selected/effective, MD/Flip available. Future
  retired:true metadata retained for protected offroad cleanup, noactualretirement.
  CI40325554976 Linux1634/56skip+62/94/119/11/11, Windows pass; model/API56,
  web34,Wiki25 overlap. No Jetson runtime/model change. Raw private.
  Details: docs/canfd_spas_blinkers_20261026.md and
  docs/external_model_catalog_20261026.md.


- On 2026-10-26, owner requests visible repeat then0.2s-start/existing-hold10s.
  Continuous3s repeat114SPAS2/2.971s gives4lamp cycles, errors142stable. Only
  test7/8 total duration extended10s; Panda directional limit3s and all guards
  unchanged.9cd699d29c normal Git Pull/reboot, CI40319488152 passes1177/40skip/
  362subtests; local81+Wiki25 overlap. After6s stable preflight, pulse/hold
  attempt emits2pairs then stockEA->EC gap abort; bus2error0->200/TXerror177/
  error-passive, observer cancels0. No lamp/nohold/noUDS; ten-second hold NOT
  reached. Injectionbus0, errorbus2, exact failedframe/rootcause unknown. Both
  streams shareEA with differentpayload; counter checks do not prevent wire
  contention. Further passive60s201stable/errorcounts0/no warning or busoff,
  lamps off/test0/mode2, snapshotfalse/onroad/P/inactive restored. N16/DM/
  cameras/odom1200validconsecutive,pose1199healthy,mean40.658/max47.417ms,
  link/HUD/signal60/60,NAVabsent. No further active trial, no Jetson update.
  Details: docs/canfd_spas_blinkers_20261026.md; raw private.

- On 2026-10-26, owner challenges SPAS patch fidelity. Re-read both supplied
  f8448120/04dd4119 and execute combined original method offline with real packer,
  Params blocked: no replies still gives147SPAS2/300ticks, first0.06s then20ms,
  counter0db65, UDSextended0s/288301at50ms/keepalive1,2s/canceldefault. Adapted
  acknowledged Session gives0SPAS2 with noACK. Our parked coexistence tests also
  used stock-counter abort, stock-seeded counters, max3s and actual25-26ms mean
  TX-echo intervals, unlike original frame%2 cadence. Retract claim APRK silence
  is prerequisite to lighting and any claim original method failed. Both owner
  report and our lamp feedback show stock-active illumination. Hold was cancelled
  by our guard, so sustained-hold failure is not established. Bus2error+22 remains
  real, cause unresolved. No runtime/guard relaxation in this re-review; faithful
  reproduction and sustained hold acceptance remain incomplete. See correction
  in docs/canfd_spas_blinkers_20261026.md; offline raw result private.


- On 2026-10-26, owner requests generic CAN-FD SPAS indicators and comparison of
  continuous versus short-start/existing-hold. Trial-only a45792a0e2 uses exact
  ECAN SPAS1/24+SPAS2/32, fresh driver input and acknowledged/quiet ECU handoff;
  no Ioniq-only restriction on the normal SPAS path. Startup IntFlag/Capnp bug
  fixed f8dd37ca28 with actual-schema regressions and normal Git Pull/reboot.
  Actual 0x7B1 extended request gets no0x7B9 reply; stock50Hz never stopped,
  no disable/directional command in acknowledged trial, bounded recovery locks.
  Contributor reports same no-ACK/stock-zero conflict. Separate max3s P-only
  coexistence tests have independent Panda P/zero/pedal/stalk/stock/CRC/counter/
  rate guards and30s cooldown, noUDS; pulse/hold layout Ioniq5PE only. First
  start2frames blocked/cause unproven; repeat14directional frames lights left
  then stops~0.36s on stockcounter3c->3e.0.2s pulse-only8frames nofeedback;
  pulse+hold8frames lights~0.4s,holdbit~0.147s then stockgap abort: sustained
  holding UNVERIFIED. Bus2errors120->142 during latter, stable142 in subsequent
  passive60s; prior busOff95/TXlost1 unchanged, bus0/1errors0. Further active
  trials stopped, no right/visual/road or reliable automatic replacement claim.
  NativeCI40315922993 passes1173/40skip/362subtests;189desktop+25Wiki overlap.
  Panda H7 installed signature verified. Test0, AutoBlinker2 preserved, snapshot
  absent/onroad restored; old Jetson USB2CAN workers absent/can1down-listen/TX0.
  Final60s N16:1201validconsecutive model/odom,1200DM/cameras/healthy pose,
  mean40.675/P9944.904/max47.820ms,0>50,link/HUD/signal60/60; NAV absent.
  Only carrot-nav-blink; no Jetson runtime change. Details:
  docs/canfd_spas_blinkers_20261026.md. Raw evidence private.

- On 2026-10-26, owner requests web reboot-selected shared eGPU/Jetson big models,
  internal CD210 fixed; N16 NAV/NOO, MDv3 and Flip Flop selectable with download,
  protected cache deletion/hide/restore. Official MD/Flip ONNX share35976b11,
  PKLs differ; no PKL/TRT equivalence or eGPU hardware inference claim. Signed
  N16 host0d4947499931/64822535B and MD/Flip559e560e8529/64822428B verified.
  Fix standalone host import ROOT before normal server probe; normal boot updater
  and actual parked Flip->N16 selection tested. Flip60s1200validconsecutive,
  mean36.841/max43.009ms; N16restore1200validconsecutive model,mean40.255/max45.968;
  one DM observer gap not proven producer drop. Models/HUD healthy, no>50 in
  these windows, no AB/harddeadline/road claim.143routepoints/2maneuvers arrive
  but GPSno-fix/heading invalid; owner says navigation phone indoors, validNAV
  pending. DATA~6.6GB free. PR568 Tesla additivefields24/25 preserveIoniq22/23,
  nativeCI40302082309 passes1054/40skip/362subtests; noTesla hardware acceptance.
  All work only carrot-nav-blink; wip merge deferred. Details:
  docs/external_model_catalog_20261026.md and docs/pr568_trial_integration_20261026.md.


- On 2026-10-26, owner requests PR567 and PR563 review/application.
  PR563 sourcec14c2cab03 on carrot-nav-blink adds reverse CUDA constructor
  cleanup, atomic individual plan/sidecar publication and malformed-cache
  fallback; N16/inference/USB/vehicle logic unchanged. Independent Windows
  new tests26fail/8pass/1skip before,34pass/1skip after; expanded47pass/1skip
  and9Linux-sendmsg-only failures. CI40293651197 passes1612/56skip+62codec/
  94update/119nav/11storage/11network andWindows. Contributor hardware timings
  remain attributed, no local GPU OOM/latency/road claim. Prepared032cde486b
  bundle64813444B/1136files verified; exportedpaths identical toCI source.
  Owner explicitly approves signing-key-path lookup/sign/publication after
  initial automatic-review block. Signed032cde486b published/HTTPS fullhash
  verified and selected; N16 unchanged. Finalpin ed6723245b CI40294246490
  Linux/Windows pass;24local model-pin checks pass. No live install/latency claim;
  normal Git Pull/BOTH restarts. PR567 e2fac438 is optional exact Konik
  A1M/NX16 J4012-kernel manual installer, not needed for563/current hardware:
  not integrated/enabled. Details: docs/jetlink_konik_nx16_recovery_20261024.md.

- On 2026-10-26, owner requests PR564/562 review and necessary integration.
  PR564 9d2a435ed332 selects existing spawn=True only for qcomgpsd; preserve
  TICI/onroad/external-GPS conditions and control checks. Import actual-process
  crash/restart/duplicate/stop/fork-state regressions. New selection check fails
  old Windows code; revised49pass/4POSIXskip per branch. Linux startup-recovery
  164pass each: NAV40293232812/Wip40293233388/Blink40293263275; both maintained
  eGPU compatibility checks pass, lint/docs validator pass. Code NAV4ad26a8d2a,
  Wip2fe2caf608,Blink753f15b545 published single-parent. PR562 remains52e05c01:
  callback reassertion already integrated; retain empty-port/conflict guards,
  reject unconditional attached-boot cut/nonzero override/global link block.
  No new physical GPS, current, road or all-stall cure claim; no live install.
  Comma Git Pull/restart delivery, no Jetson update/model change. Review:
  docs/pr564_562_review_20261026.md. Unrelated concurrent Jetlink work preserved.

- On 2026-10-26, owner reports audioTurn lamps extinguishing at intersection stop.
  Latest drive sourceab4fc46: leftcue195.697s,on195.919,latActivefalse197.882
  at1.05km/h,desire none197.932,stop198.177,lamps off198.409; navigation stays
  left during~62sstop. Five full-schema closed logs66893681B/hash verified.
  Old gate tied hold to steering output and desire loss. Held ATC turn now
  follows fresh lateral permission(active or AlwaysLateral,latEnabled,no fault,
  drive),new cues/lane still requirelatActive. Physical completion requires
  moving>=1km/h,selectedsteer>=30deg,healthy fresh livePose heading change>=20deg,
  thencenter<=10deg0.4s. Heading wraps/stopped drift handled. Before-entry nav
  cancel/manual/stale/session/4s-unconfirmed/300smax gates stay; BT unchanged.
  Unshipped angle-only prototype ended early after49.5deg departure correction;
  rejected. Recorded-input replay old right/leftend149.936/197.907s,new153.188/
  270.410s,1054/1054 selected stop samples held. Replay omits live CAN feedback/
  driver ownership,not physical lamp acceptance.109focused/25Wiki pass; native
  LinuxCI40264474584 broad1577/56skip+62/94/119/11/11 and Windows pass;prod lint/
  docs validator pass. KO/EN/catalog/trialWiki patch synchronized,publicWiki stays
  wip-owned. Only carrot-nav-blink published and normal Git Pull/restart installs
  b757f3923c; fresh offroad/panda ignition/controlfalse and installedhashes match.
  Mode2/AlwaysLateral1 retained,no snapshot hold/onroad transition/CAN injection.
  Host605e7e2d7c/N16 unchanged,noJetson update. Physical road acceptance pending.
  Details: docs/jetson_bluetooth_blinker_20261025.md; raw evidence private.

- On 2026-10-26, owner requests physical turn indication at audioTurn rather
  than waiting for turn desire. SelfdriveD latches exact existing event timestamp/
  direction in additive SelfdriveState fields; sound priorities/conditions stay.
  Comma source starts once from fresh cue, holds before turn desire, releases at
  matching desire end; stale/manual/navigation cancel and no-replay gates remain.
  Mode2 actual lane-change timing and Bluetooth behavior unchanged. 83 focused
  checks incl actual event method/source loop and Capnp,25 Wiki pass. Linux
  CI40239177298 broad1551/56skip plus62/94/119/11/11 and Windows pass.
  Only carrot-nav-blink published; normal vehicle Git Pull/restart ab4fc46f2a,
  ordinary native build and manager startup complete. Fresh offroad/panda
  ignition/control flags false before/after; no snapshot hold or CAN injection.
  Web timing text and schema verified; owner's mode2 preserved. Host605e7e2d7c
  and N16 unchanged, no Jetson update/reboot. Real ATC lamp acceptance pending;
  no onroad/model-health claim. KO/EN guides and trial Wiki patch synchronized.
  Details: docs/jetson_bluetooth_blinker_20261025.md; raw evidence private.


- On 2026-10-25, owner extends trial indicators: AutoBlinkerControl0 default,
  1 low-speed Bluetooth hold/same-button cancel/turn completion plus ATC turns;
  2 adds actual ATC lane-change start/finish, excluding waiting. Explicit Ioniq5PE
  only. One-shot B1 starts lamps; acknowledged actual illumination enables a
  fresh350ms lease through existing 0x1EA indicator hold bits. No B1 held frames.
  Manual <=5km/h entry, steering30deg then within10deg0.4s moving completion,
  max300s; unconfirmed starts expire4s. Driver/session/stale gates retained.
  Rapid opposite input waits OEM completion, latest request expires3.2s. Parked
  13-frame trial left then right0.8s later gives CAN-feedback L3/R3/off, no CCTV.
  45-frame full-lever prototype failed/reverted; not acceptance. Mode2 origin
  metadata does not change steering/admission. 67 focused,28 native desire,
  8 native packer,25 Wiki checks; final Linux1535/56skip plus62/94/119/11/11
  and Windows pass CI40176869863/40176926962/40177214703. Counts overlap.
  Signed605e7e2d7c/64801709B HTTPS/hash verified, normal Jetson updater installed;
  comma b1f5fe4fe2 normal Git Pull/restart, N16 unchanged. Only carrot-nav-blink
  published, based carrot-nav24c1ba5e4b. Web mode0..2 present/current0.
  Final60.002s1200 valid consecutive model/DM/both cameras/odom/pose, mean40.188/
  max49.603ms, P/inactive guards all good; N16/blinker/health60/60, HUD59/60.
  Both snapshot holds/watchdogs restored/exited. can1 500k LISTEN-ONLY, postboot
  TX0/errors0, RXdrops82 unchanged. S2 disconnected; actual BT hold/cancel and
  ATC turn/lane-change physical acceptance pending, no road/deadline claim.
  Public Wiki remains wip-owned; trial KO/EN patch staged. Raw evidence private.
  Details: docs/jetson_bluetooth_blinker_20261025.md.


- On 2026-10-25, owner authorizes only carrot-nav-blink publication and normal
  installation, based on carrot-nav24c1ba5e4b; maintained branches unchanged.
  Physical Bluetooth blinkerLeft/Right are separate from lane-change actions;
  per-remote double/long options permit fast press. Explicit trial profile only
  Ioniq5PE + PEAK0c72:000c/B1-3c1; manual requests allowed while driving/engaged,
  preserving fresh CAN, stale/repeat/session/driver priority gates. No hold/ATC/
  hazards. Signed277fd6c9a7/64796760B HTTPS verified and normal boot updater
  installed; upstream GPL PEAK source built/loaded automatically for5.15.148-tegra.
  N16 unchanged. Comma39ded79393 normal Git Pull/restart fixes source clock sampled
  before SubMaster reception (future-age false rejection); actual isolated source
  40/41allowed, no CAN. CI40173150535/40173247912/40173798398 pass Linux/Windows;
  35focused indicator,72priornative BT,829priorweb; counts overlap.
  Final60s1200validconsecutive model, DM/cameras/odom/pose healthy; N16/HUD/blinker
  ready60/60,mean40.506/max47.645ms, P/inactive; no road/deadline claim.
  S2 left/right physical mappings and gesturesOFF saved through guarded web API.
  S2 disconnected; reconnect timed out, no integrated CAN TX/physical validation.
  Owner asked to wake remote, stock stalk cycle then parked L/R acceptance.
  Snapshot holds restored; raw evidence private. Details:
  docs/jetson_bluetooth_blinker_20261025.md.


- On 2026-10-24, owner requests further measured Jetson latency improvement.
  NAV HUD libx264 encoder/conversion pools default one worker each; actual
  FFmpeg16->2threads,462x1920/10FPS/all-I/bitrate/priorities unchanged.
  Wip common optional flag/tests only, no HUD default/model/runtime change.
  Parked A/B/A means39.724/39.524/39.611ms; repeated B/A39.577/39.627ms:
  gain0.143ms versus surrounding means,repeat0.050ms/P99gain0.888ms.
  All model/DM/cameras/odom valid consecutive,pose healthy; no hard50ms claim.
  HUD pause improves~1ms but combines renderer/encoder/USB resources; USBsend
  does not improve,not proof of wire contention. Inference cores0/1 trial
  39.587vs39.591ms gives no meaningful gain; masks restored,not adopted.
  Restored-affinity59.500ms tail retained; full latency/locationd cure unproven.
  126desktop/7skip; native Orin codec geometry/color/count checks pass both
  modes/sizes. NAV CI40098966251 passes1468/56skip+94update/119nav/11storage/
  11NAT/62codec plus Windows; Wip40098976544 passes. Signed64749015B host
  c3f2aeebf6 full HTTPS/hash verified; normal Git Pull/restart e5abf9928f and
  Jetson boot updater physically installed it,N16SHA01effc67 unchanged.
  PinCI40099276579/eGPU40099276515 pass. Final59.907s1198 valid consecutive
  model/DM/cameras/odom/healthy pose,mean39.427/P9943.760/max49.844ms,0>50;
  no alerts,all P/inactive guards,NAV/link/HUD119/119. Display10Hz,30/30 map
  advancing and signal online,decode drops0; no physical visual/road claim.
  Original snapshot absence/onroad restored,watchdog exited,trial overlays
  absent; no new affinity policy. Raw private. Details:
  docs/jetson_regression_isolation_20261024.md.

- On 2026-10-24, owner reiterates map-after-inference/HUD-next-frame trial.
  Prior DIRECT_MAP=0 did NOT test this. Exact-N16 negotiated map references
  move uint8 packing/transmission after camera submission; current camera/nav
  vector preserved, one source-aged cache, route/cancel/reset/gap/expiry gates,
  150ms transit+50ms use reserve, no same-image TTL refresh. New map may apply
  one nominal50ms model cycle later; no driving-equivalence/road claim.
  Parked valid-NAV ON/OFF120s each2401 valid consecutive model, healthy DM/
  cameras/odom/pose, no alerts, NAV/link/HUD120/120. Means39.778/40.317ms,
  P9944.546/44.947,max48.033/48.284,0>50: mean gain0.538ms/1.33%.
  ON reference use99.873%,critical393476B vs458996B,IPC84B vs60B; map staged
  ~5Hz,server25.624/25.588ms unchanged. Earlier mixed-NAV baseline40.445
  kept separate.239desktop/44skip; Linux1468/56skip+94update/119nav/11storage/
  11NAT and Windows/eGPU pass. Signed64748504B host0fb6c73926 fullHTTPS/hash
  verified and normal boot-updater installed; N16 SHA01effc67 unchanged.
  fc2109c436 defaultON,explicit JETLINK_DEFER_NAV=0 and old-peer fallback;
  final-default CI40080920733/eGPU40080920752 pass. Wip N16/runtime unchanged.
  Earlier direct zoompilot main d24328d differs from pinnedb1d70418 only in
  formatting/test text; SysfsGadget per-port LPM hint yields actual repeated
  ON41.131/OFF40.142ms,NAV117/119of120,0>50. Scoped root pipe/journal lease
  tested idle30.152s,EOF,SIGTERM,SIGKILL recovery; originalu1_u2 restored.
  NAV907cfc5 enables measured LPM-off lease/deferred8KiB; production lease
  now owns exact active port, not a permanent global quirk. Deferred32 alone
  moved waits, no meaningful mean gain;8KiB alone higherCPU/no mean gain.
  Wip5bbaf88234 has common opt-in transport only; both CIs pass. No pressure
  soak, hard50ms bound or full disconnect/locationd/reboot-root-cause claim.
  Final normal defaults60s:1200 valid consecutive model/cameras/odom,1201DM/
  healthy pose,NAV/link/HUD60/60,mean39.612/max46.309,0>50,reference100%.
  USB HUD/map60/60 fresh in OFF/ON,960x540 advancing,decode drops0; screen0
  excludesmode7preview, not modelNAV. Finalfc2109c436 tracked-clean, no trial
  modeld/jetlinkd flags, snapshot absent/onroad/P/inactive/pose verified;
  private root0600 boot-env profile deleted. Normal production LPM lease stays.
  Details: docs/jetson_regression_isolation_20261024.md.
  Raw logs/private restart environment excluded from publication.

- On 2026-10-24, owner requests one-at-a-time Jetson regression review and
  zoompilot hints. NAV a559fcd971 is installed via guarded normal Git Pull;
  host69c4642789/N16 unchanged. Shared-input/full-reply/CPU-overlap/native-image/
  direct-map trials are restored. Legacy large writes average38.121ms versus
  bounded requests40.846ms, but recorded325-367ms allocation stalls forbid
  claiming the legacy path fixed. Camera EGL shutdown cleanup reduces restart
  orphan growth44.93->3.164MiB, not zero graphics leak. Correlated trace finds
  FunctionFS completion worker queued30.891ms; matching send35.402ms overlaps
  server26.683ms, responsewait0.357ms. Trace81.743s/max47.378 has no>50 event,
  so not proof of all-tail cause. Tracing disabled; inactive instance EBUSY.
  Final defaults120s/2402validconsecutive model,mean40.866/max49.483,0>50;
  NAV invalid120/120, pose healthy. Earlier default runs still exceed50.
  zoompilot5b87a72 pins jetlinkb1d70418: enqueue without draining completions,
  bounded1MiB backlog,8KiB AIO and LPM-off are candidates, NOT installed here.
  Actual Jetson USB5000Mb/s U1/U2 enabled; comma extra_free_kbytes0 and FFS
  log_disable0. Read-only comparison only, no new sysctl/LPM/priority change.
  Model map-after-GPU/HUD-next-frame proposal remains unimplemented/untested;
  DIRECT_MAP=0 is conversion-only. Keep this distinction and unresolved50ms
  requirement. Wip30d2fd68ac fixes obsolete idle-session diagnostic fixture;
  Linux/Windows integration40075577257 passes. Reports:
  docs/jetson_regression_isolation_20261024.md and
  docs/jetson_usb_request_allocation_20261024.md. Raw evidence private.

- On 2026-10-23, owner requests review/application of PR560/561/562.
  560 staging/os fix already in e4779e059a; retain newer N16 defaults. Add
  missing full2066-output precedence; actual parser regression fails old/passes
  corrected.561 adds exact-state absent-/proc DHCP cleanup to existing5s wait;
  default-OFF g1 ADB handoff also requires privileged-owner/nonwritable marker.
  No marker enabled; PC ADB impact/sysfs race and physical Konik limits retained.
  562 unconditional attached-boot cutoff/nonzero override/link-block rejected;
  adapt callback reassertion only under original empty-port/conflict gates.
  Common helpers both branches, parser NAV only.126desktop pass/31POSIX skips;
  Linux CI passes NAV1244/56skips,Wip861/2skips plus nav/storage/update/NAT
  suites as applicable; both Windows installers pass. Code NAV5d2437da6c and
  Wip190f96241c published single-parent. No live install, host bundle or model
  change; Git Pull/comma reboot. PRs not merged unchanged. See
  docs/jetlink_pr560_562_review_20261023.md.


- On 2026-10-23, owner requests contributor6914f6ce/fbe9a887 and live validation.
  NAV negotiates connection-owned size-sealed memfd,60B framed input token,
  synchronous USB and legacy fallback; nonce/generation/age/reply gates remain.
  Fix invalid warp destination to drain submitted GPU before fallback; add
  IPC bytes/shared-use scalars to existing timing aggregates. Common DHCP stop
  waits<=5s for exact owned process; no forced kill/rebind/ownership bypass.
  Wip DHCP only; existing signed host54e706fa05/N16 stays. Normal comma Git Pull
  and reboot, no host bundle required. Read-only P baseline120s/2401valid,
  mean38.852/p9942.717/max45.374ms,zero>50; NAV absent. Native validation and
  deployment details: docs/jetson_shared_input_integration_20261023.md.
  Published NAV819ce67c7d/Wipa7658f4b6a; Linux CI passes(NAV1202/56skip,
  Wip820/2skip broad, other update/nav/storage/NAT checks). Actual offroad QCOM
  copyout/numpy+receiver64hashes match,4sessions isolated. First root observer
  prematurely created two msgq files: agent-caused permission/restart window,
  exact ownership restored, observers drop user; normal second reboot restores
  HUD too. Final120s2400validconsecutive,mean37.845/p9941.556/max43.692ms,0>50;
  pose healthy,HUD119/120. Repeat60s1200consecutive,mean37.834/max44.101,0>50,
  HUD/signal60/60 on both devices. IPC2402calls exactly60B/shared1. No ABBA,
  road/deadline claim. Naver sender connected but route/TBT absent expired;
  supplied1.28APK still advertisesnm127,JSONworker2s age gate remains, fallback
  off_route=true is not proof of physical route deviation. Valid NAV pending;
  no expiry bypass or APK modification. Raw private; no Jetson update.
  Follow-up sender guidance resumes without code change:17route points,TBT
  left1064m,fresh external position.30/30 maps ready+matching nonzero shared
  nav_map/navigation hashes; actual screen960x540 advancing,decode drops11
  unchanged. Mode0 excludesmode7preview,not model input. ActiveNAV60s1200valid
  consecutive model/DM/cameras/odom/pose,mean37.897/p9942.085/max43.448ms,0>50,
  HUD/signal60/60. Restoration trigger unknown; no road/engine-hash claim.

- On 2026-10-23, owner requests existing signal observations on Jetson USB HUD.
  NAV forwards bounded allowlisted4KiB/20-track metadata in existing10Hz HUD,
  drops optional signal field first at96KiB budget; no extra image/message.
  Original camera dimensions/EOF accompany JPEG; renderer-only adapters reuse
  status ring and road boxes, clock/duplicate/frame-reuse/expiry/session gates.
  No vehicle writes, model/control/deadline/priority change.98desktop checks
  pass/2native skips including actual renderer/draw doubles. Linux1142/56skip,
  94update/119nav/11storage/11network and Windows installer pass;26pin checks/1skip.
  Signed host54e706fa05/64707580B/42c2951e full HTTPS/hash verified,1099files.
  Synthetic1-track232B/sample; no actual vehicle latency/screen/road claim.
  Signed runtime for Git Pull/BOTH reboot; wip records only. See
  docs/jetson_usb_signal_display_20261023.md for final release validation.

- On 2026-10-23, owner requests contributor fc02df9/e812f68 integration.
  Include prerequisite936ea57 native image conversion and os initialization fix.
  Exact N16 model/spec defaults direct compact-map scatter and exact C uint8/FP16
  lookup ON; explicit env0 retains original paths, other models unchanged.
  Native compile/load/self-test failure falls back to NumPy; no per-frame build.
  Preserve scalar/state validation, expiry/raw maps, projection and USB deadlines.
  Windows94pass/34native-POSIX skips; combined real-C/session/state checks use
  Linux CI1117/56skip+94update/119nav/11storage/11network and Windows pass.
  Source e4779e059a signed64702473B/f17dd14a runtime HTTPS/hash verified;
  1097 committed payload files,26 pin/bundle checks pass/1skip.
  No local Orin/USB/road benchmark or additive timing/tail cure claim.
  Vehicle off, publish signed runtime for Git Pull/BOTH reboot; wip record only.
  See docs/jetson_n16_staging_integration_20261023.md for validation and release.

- On 2026-10-23, owner requests contributor136119c/2e971ad review, then explicitly
  requests publication without vehicle tests (Jetson off). NAV accepts exact
  N16/spec-negotiated2066/18580-float replies, saving66056B/frame, preserving
  full host/device-state validation, raw/old/v3 fallback and reset semantics.
  Overlap same-frame CPU fill with existing draining warp hook; no asynchronous
  USB, model/priority/deadline/control change.119 desktop checks/1POSIXskip;
  added GPU-state reset/omitted-NaN,10 malformed IPC and actual stream tests.
  Contributor38.898ms is prototype bench evidence, not our hardware result.
  Source e7ff007ddc LinuxCI1062/56skip+94update/119nav/11storage/11network and
  Windows installer pass. Signed64695651B bundle e72bab4b HTTPS/hash verified,
  all1091 files committed;26 pin/bundle tests pass/1skip. Publish bundle+pin
  for normal Git Pull/BOTH reboot; wip record
  only (different model/state runtime). Vehicle read-only, raw private. See
  docs/jetson_n16_projection_integration_20261023.md for final release/CI.

- On 2026-10-23, owner requests forcing SCC object state during no-lead stops.
  Camera-SCC CANFD builder trials HUD_LEAD_INFO/OEM SCC_ObjSta 0->2 only after
  final ACCMode1/StopReq1 and the existing stop controller/interlocks. Real
  lead states/distances/speeds remain intact; no RX or radar/planner mutation,
  no latch after departure. Non-camera builder stays unchanged because its
  object payload differs. No new setting, aReq/jerk/band/retry change, or live
  vehicle install. Owner reports rollback concentrated on a backward slope;
  recent no-lead approaches support further study, not a proven object gate.
  Prior selected stock26 all contain object state2; prior9 failures do too.
  Desktop231 focused checks pass with Params I/O blocked; three new cases
  fail original/pass revised. Recorded-input1074-packet open-loop comparison:
  840 change only state bit109 plus CRC,234 identical. This does not establish
  ESC acceptance, physical stopping or a road-safe cure. Evidence stays private
  under .analysis/archive/2026-10-23/stop-1116; normal Git Pull/reboot delivery.

- On 2026-10-22, user reports red Jetson startup and requests latest-drive review.
  Rearm bounded HELLO grace only after confirmed offroad host absence; retain
  onroad/unknown-state failures and stop detach from extending grace forever.
  Connecting-only status lease8s covers3/5s HELLO+2s retry; other/model/health
  freshness3s unchanged.71 desktop checks pass on each branch; both Linux CIs
  pass (NAV1008/56skips, Wip801/2skips broad, plus update/nav/storage/network).
  Ten hash-verified rlogs: latest12:09-12:13 N16 active only final66.223s,
  1326 valid consecutive outputs, mean42.369/p9946.531/max78.483ms,5>50,
  no fallback or pose input failure. Prior132.230s2645 outputs,6>50 and one
  camera-sync frame skip0.95s after join matches odometry invalid/pose inputs
  bad/locationdTemporaryError; camera captures continuous. Latest60.713ms
  call has roundtrip55.08 vs server25.50ms, other warp/server tails remain.
  No complete latency/locationd cure or cable-root-cause claim. Raw private,
  vehicle read-only; normal Git Pull/reboot, no Jetson bundle. See
  docs/jetson_startup_drive_review_20261022.md. Both branches single-parent.

- On 2026-10-21, paired USB trace localizes50.092ms call to comma reply
  rearm:8.496ms userspace gap after first read, worker queue0.051ms,
  completion-return0.094ms; normal-priority watchdog wakes sleeping reader.
  GIL inversion inferred, lock not directly traced. Separate watchdog runnable
  wait25.533ms. FIFO1 trial stops at61.65s on observer camera/model gap
  (observer88.65ms gap), no causal camera-regression claim; priority restored.
  Coalesce watchdog wakes against earliest pending timer; preserve earlier-arm,
  close, expiry/cancel and outside-lock abort semantics. Old1000-write test
  fails2002notifications; new passes.73NAV/62Wip desktop checks and both CIs pass.
  GPU signed default activation9cfe verified via normal boot updater, no overlay.
  Normal Git Pull/reboot installs cd986d7e9d; two120s windows4800 calls,
  mean42.443/max48.327ms/zero>50. First observer omission recovered valid in
  original rlog; buffered repeat2400 consecutive valid model/DM/both cameras,
  pose healthy. NAV/HUD/preview240/240 ready/fresh. Watchdog~0.77 switches/s
  vs prior short trace106.9/s; original OTHER policy. No hard deadline/road or
  all-locationd cure claim. Wip source2ea4415ac2; no host update for this fix.
  See docs/jetlink_watchdog_latency_20261021.md; raw private.


- On 2026-10-21, user requests enabling GPU recurrence if beneficial, then
  tracing/fixing remaining >50ms calls. NAV defaults stateful TRT recurrence ON;
  explicit env0 retains diagnostic host path, Wip backend/model untouched.
  Same N16/live NAV/USB HUD/FIFO2 OFF/ON/ON/OFF120s: means44.294/42.414/42.439/
  44.314ms, no frame-ID gaps or invalid model/DM/pose; ON2 counts2399 not strict
  >=20Hz. Mean gain1.877ms/4.24%; both modes2>50ms in240s, tail NOT fixed.
  ON worst60.985ms has same-frame server27.89/roundtrip55.32ms; investigate
  outside-server path rather than call it GPU inference. HUD480/480 fresh,
  NAV preview479/480; NAV ready471/480 with position/route-position exceptions.
  67 focused desktop regressions pass. Signed runtime deployment/trace follow-up
  recorded in docs/jetson_gpu_state_activation_20261021.md. Raw private.


- On 2026-10-21, user requests review/integration of tjdgus200 7cbedfe/8f0cd37.
  NAV gains default-OFF GPU recurrent state with all-state finite scan, reply
  event and same-stream trailing feedback/reset; no async USB/model/deadline
  changes. Wip lacks N16 stateful infrastructure: common C3/C3X eligibility and
  record only, preserving model choices. Exact tici/tizi/mici + aarch644.9.103,
  dynamic owned DWC3 workers, FIFO2 lease/restoration unchanged; C3 unmeasured.
  Actual guarded offroad Orin N16 OFF/ON/ON/OFF,250frames each incl3 resets:
  all outputs exactly equal; means26.828/24.633/24.631/26.743ms (~2.153ms gain).
  Actual CUDA checks all65536 fp16 patterns plus signed fp32 finite/Inf/NaNs.
  Initial diagnostic child missing video/render groups failed before inference;
  corrected account groups pass; existing runtime691566 restored automatically.
  Original offroad parameter restored; final60s model/DM/cameras/odometry each
  1200 valid consecutive at20Hz, livePose1200 healthy; FIFO2/N16 ready.
  Native timings exclude USB/DM/live NAV,
  not a full-system/road/locationd fix.112 focused desktop tests pass; Linux
  socket/fcntl checks use CI. Signed runtime pin and live GPU opt-in unchanged.
  NAV a51dcb02d5/wip e925a3cce4 Linux integration and Windows installer CI pass.
  See docs/jetson_gpu_usb_review.md; private diagnostic scripts/logs excluded.


- On 2026-10-21, owner requests restoring comma-to-Jetson USB display traffic.
  Nav-only new receiver capability selects bounded snapshot plus at most two
  32KiB media fragments during GPU execution; old receivers retain Wi-Fi until
  updated. Preserve N16 and FIFO2 helper, no ESP32 return. Parked120s Wi-Fi/USB
  each2400 consecutive valid model frames, healthy pose; mean44.256/44.226ms,
  max63.704/63.361ms,3/2 above50. USB adds~0.644MB/s,7% of9.18MB/s model input;
  main-threadCPU+1.63ms/frame, wholeCPU78.38->77.13% is not causal attribution.
  Phone960x540 video and mode7 preview fresh120/120 USB samples. NAV validity
  route_position throughout USB: no valid-route driving or full deadline claim.
  Wi-Fi return60s1200 consecutive valid each,mean44.381/max52.838,two>50.
  Signed host691566f0fa published/HTTPS verified, N16 unchanged. Ordinary
  Git Pull/comma reboot682ceeb484 and normal Jetson boot update verified; no
  manual cache/SD patch. Final120s NAV ready120/120,2400 consecutive valid
  model/DM/both cameras,pose healthy;mean44.174/max57.566ms,two>50. HUD/preview
  fresh120/120,phone video no decode drops. Display~0.707MB/s(7.70%). USB stays
  applied; temporary offroad/overrides cleared. Wip alreadyUSB: models unchanged,
  Cinquev2 Jetson and MDv3 eGPU. See docs/jetson_usb_hud_restore_20261021.md.

- On 2026-10-21, owner rejects ending Jetson latency trials with diagnostics
  restored only. Retain FIFO2 USB completion scheduling through a session root
  helper on tested mici/aarch64 Linux4.9.103. Discover actual dwc3_bh_work
  workers in isolated filtered trace, not hard-coded u17; validate kernel task
  and starttime, bound leases, restore at owner EOF/signals, journal for next
  startup after SIGKILL. Shared workers remain a limitation. Preserve serial
  reads, user CPU placement, N16/other branch models,150ms IPC and validity.
  Manual normal-NAV120s/2400 calls max49.81ms with no>50; full logs consecutive.
  Automatic helper60s mean44.51/max50.94ms,one>50/1201 observed consecutive;
  ten-second reactivation/EOF cleanup pass, NAV route_position invalid. No hard
  deadline, complete locationd cure or road stability claim. Common Git Pull/
  comma reboot delivery; no Jetson image/bootstrap update. Raw evidence private.
  See docs/jetlink_usb_completion_priority_20261021.md.
  Published nav040f000e1b/wipc5a5876b68; both Linux/installer CI pass. Actual
  guarded comma Git Pull/reboot installs040f000e1b, N16 sameSHA active; automatic
  new-worker FIFO2 retained. Final60s model/DM1201 valid consecutive each,
  ~20.011Hz; model mean44.07/max48.57ms,no>50,pose healthy. NAV position invalid,
  so no full-NAV/road claim. No Jetson update or manual priority script needed.

- On 2026-10-20, PR559 review accepts independent default-off OnnxBsdEnabled:
  unload BSD network while lane recognition/snapshots continue; vehicle BSD stays.
  Existing ShareData users must opt into camera BSD. General TCP7711 telemetry
  removed, fresh Tesla DAS_road fields retained. Correct concurrent refresh order,
  clear results on transitions and reject old-generation camera work/results;
  Web lane-only readiness/OFF state and settings grouping fixed. Three new
  regressions fail original PR/pass corrected; 142 desktop Python tests with
  platform doubles, 261 web tests and25 Wiki tests pass. Both maintained branches,
  single-parent; Git Pull/reboot delivery, no vehicle install or measured-RSS claim.
  See docs/pr559_visual_bsd_20261020.md.

- On 2026-10-20, owner clarifies initial red errors are comma upper-right
  Jetson badge. Distinguish normal boot-runtime handoff; first-handshake
  timeout/explicit no-reader wait stays connecting for<=120s before first ready.
  Preserve model/protocol/signature/cleanup/runtime failures, deadlines,
  transport retry and actual control alerts. Korean waiting/preparing badges.
  Nav122/wip120 focused tests; actual C4 draw method desktop render checked.
  Further drive review finds missing model frame18031 present in both cameras,
  SOF skew11.302us; recorded metadata passes existing pairing. Exact reader
  delay remains unknown. Add bounded previous/current-cycle camera gap trace,
  <=1Hz on gaps only, no validity/model change. Native fake-input overhead
  ~11us/pair; not real camera timing or a locationd fix. Comma Git Pull/reboot;
  existing signed NAV host pin retained. No live install. Raw private.
  Nav CI39389864670:94root/923broad(56skip)/119nav/11storage/11NAT pass;
  wip CI39389916455:735broad(2skip)/119nav/11storage pass; both Windows pass.
  See docs/jetson_startup_badge_20261020.md.

- On 2026-10-20, owner clarifies missing map is Jetson USB screen mode7.
  C4 NAV256 preview is fresh but absent from host snapshot/files; received
  phone960x540 video is a different map. Forward bounded PNG only through
  explicit Wi-Fi publisher opt-in; validate source/transport age, digest,
  dimensions and decode in host HUD adapter. Preserve96KiB budget and hide
  stale/missing images. Desktop55pass/2skip, actual draw method with graphics
  double; physical activation pending Git Pull plus BOTH reboots. No live patch.
  DATA live40% used/9.53GiB free, fixed16GiB inside40GiB image on119.375GiB card;
  capacity adequate, no resize/cleanup. Three full drive segments show one
  camera frame gap18030->18032, invalid odometry, pose inputs false57.7ms,
  alert1.985s; sensors/posenet healthy, no locationd exit. Model loop max83.801ms
  is window evidence, not a unique delay cause. No alert/validity/model changes.
  CI39386479268 passes94root/868broad(56skip)/119nav/11storage/11NAT.
  Signed hostc8a95308b0 published, full HTTPS size/hash verified; N16 unchanged.
  Nav runtime only; wip record only. Raw private.
  See docs/jetson_nav_preview_drive_20261020.md.

- From 2026-10-20, user requires all normal delivery through comma Git Pull
  and restart/reboot. Design and package changes for that path; per-device
  SSH copies, Params edits, service manipulation and cache seeding are not
  normal user installation steps. Use Jetson USB patch/install only when
  the installed bootstrap cannot recover through the ordinary updater.
  Current boot-gated runtime selection requires Jetson reboot too; keep
  actual offroad and Internet throughout preparation. Do not claim a
  comma-only restart activates a new already-running Jetson release.
  See docs/jetson_update_policy_20261020.md for the delivery contract,
  AP Internet-sharing correction and outstanding end-to-end validation.

- On 2026-10-20, read-only owner checks reproduce Jetson NAS timeout while
  comma HTTPS works: AP/DNS/forwarding active, no NAT, default nft backend
  unsupported, legacy backend operational. Nav AP now owns one scoped
  masquerade rule with backend probing, offroad-only setup/retry and exact
  cleanup; Internet failure preserves local HUD Wi-Fi. No USB/OS/model change
  or live installation. Desktop70pass/4skip; CI39369739310 passes94 root,
  855 broad/56skip,119 nav,11 storage,11 NAT including real isolated packets.
  Do not claim an uncached physical Git Pull/reboot update has been validated.
  Wip receives delivery policy/docs only, preserving its runtime.


- On 2026-10-20, user supersedes earlier model deferral and requests contributor
  Jetson N16 port (reviewed cf036fa578/a1d723a6b4). Official ONNX01effc67,
  814591107B, shares eGPU N16 checkpoint96244b1f/12800 export family; embedded
  ONNX checkpoint omits step suffix. PKL/TRT equivalence is not established.
  Port identity/label only to nav; keep existing recurrence, USB inference,
  signed NAS trust and Wi-Fi/local-USB HUD. Wip model/runtime unchanged.
  Independent full ONNX checks and148 CPU raw/patched frames exactly equal;
  desktop91pass/1skip, Linux94root+845broad/55skip+119nav+11storage pass.
  Signed runtime abac23f644 and comma5a0e8158 applied under fresh P/inactive
  guards. NAS fetch timeout uses hash-verified WLAN cache transfer; normal
  boot probe builds45.3s new TRT10.3 plan and passes actual finite inference.
  Manager restart retains env/affinity; final offroad setup and daemon restart
  recover an existing disappearing-DHCP-PID cleanup race (not fixed here).
  Restore both temporary holds/onroad. Final300s model/DM each
  6000/6000 valid consecutive at19.99947/19.99927Hz,
  sender61/61 and receiver60/60 connected, USB renderer~10Hz.
  Approx20Hz only; no actual-map, road, PKL/TRT or long-stability claim.
  Raw private. See docs/jetson_n16_integration_20261020.md.


- On 2026-10-20, owner reports default-only Jetson panel with ignition/P and
  authorizes agent-controlled offroad. SD enrollment/cache succeeded, but prior
  boot gate still approved989386eb; comma a4e57bad rejects legacy USB HUD and
  dedicated AP waits for offroad. Fresh P/zero/standstill/inactive/panda guard,
  existing snapshot startup hold plus onroad cycle and30min restoration watchdog
  produce real offroad. AP starts; normal Jetson reboot/probe activates signed
  b7b463a20b and autojoins WLAN. Restore original absent snapshot hold/onroad.
  Physical USB H264 renderer reports10Hz/26 live services;12 receiver samples
  and13 sender samples connected over60s, final HUD connected. Native model/DM
  each1200 valid consecutive at19.99812/19.99857Hz (~20, not strict>=20).
  Old80eedcdd model unchanged. No map bytes, independent visual confirmation,
  road/RF recovery/long stability or new full-image claim. Nav hardware only;
  wip runtime unchanged. Raw private. See docs/jetson_wifi_usb_panel_20261020.md.


- On 2026-10-20, user requests comma-to-Jetson HUD/navigation over Wi-Fi,
  no USB fallback, and complete ESP32-S3 display retirement. S3 code, firmware,
  pairing tools and installer routes removed both branches; shared renderer
  opens USB directly, preserving Jetson panel hotplug. Nav-only Wi-Fi integrates
  tjdgus200 b09e20a1 with both-end USB display rejection and no Jetson display
  pumps in inference. Dedicated AP starts offroad; model/provisioning USB stays.
  Signed nav runtime b7b463a20b published and pinned, old80eedcdd ONNX unchanged;
  latest n16 Jetson model remains deferred. Owner SD patched6144 APP bytes with
  verbatim original setup retained; verified FAT payload/runtime pre-cache,
  independent ext4/GPT readback; DATA journal/model/key not written. Next boot
  performs one-time receiver enrollment/cache, then ordinary boot gate probes
  and activates selected runtime. SD prepared, NOT boot/hardware tested.
  Desktop52 integration and41 retirement tests/4Windows skips; Linux94 root,
  845 broad/55skips,119 nav,11 real-storage pass; eGPU and installer CI pass.
  No physical RF/display-rate/20Hz/road claim. Wip retains its separate runtime.
  Private backups excluded; single-parent. See docs/jetson_wifi_usb_panel_20261020.md.

- On 2026-10-20, user reviews tjdgus200 USB update release52a8ffee, then
  explicitly defers latest Jetson model/device work. Import optional SHA256 USB
  delivery on carrot-nav only (wip lacks prerequisite catalog/pin runtime).
  No USB manifest selected or receiver enrollment: existing NAS signed path,
  Jetson80eedcdd and eGPU n16 pins unchanged. Existing Jetson needs one local
  receiver install only to use USB delivery; signed NAS updates need no such
  enrollment. ZIP hash verified;11 source/key/doc blobs match original commit.
  Add interruption/policy-revocation/offroad-transition tests and root CI.
  Fix pre-existing host bundle missing lead_brake_lights and stale HUD test
  fixtures; production display policy unchanged. Final Linux94 root,835 broad
  (55skips),119 nav/HUD,11 real-storage tests pass; Windows installer and eGPU
  CI pass. Counts overlap. Code a863f4b763, all commits single-parent.
  Official HF now lists96244b1f/12800 ONNX814591107B/01effc67; this is availability,
  not TensorRT/equivalence validation. No model replacement, package publication,
  device connection/install or20Hz claim. See docs/jetson_usb_update_review_20261020.md.


- On 2026-10-19, offroad Mapbox review finds real navd allManeuvers failure:
  np.cumsum yields numpy.float64, rejected by device Capnp struct-list setter.
  Convert distance to Python float at serialization only. Six real-cereal cases
  fail before/pass after on nav; wip old sums already pass, same boundary guard
  ported without model/route changes. Nav93 pass/9 native-render skips; wip22 pass.
  Exact corrected source in isolated C4 /tmp trial:44 synthetic route positions,
  actual Mapbox tiles/Carrot bridge/native VisionIPC/MapInput pixels match;
  warm10.109-20.089ms, IPC+checks0.913-1.623ms. Host-shaped buffers only, no
  driving-model inference/20Hz/steering claim. Cold537ms (earlier885ms) still
  exceeds500ms gate; not fixed. Operational code/Params/processes unchanged,
  no vehicle installation. Both maintained branches single-parent. See
  docs/mapbox_instruction_serialization_20261019.md; tokens/evidence private.


- On 2026-10-19, Ioniq9 route417/19 on5032afca77 reproduces retained stopped-red
  memory after lead-follow departure: target-4.497/output-4/measured-3.616m/s2
  at road speed, no new signal tracks, gas intervention at6.395s. Retire both
  start/legacy stopped latches above5km/h; preserve low-speed hold and fresh
  moving-red approach. Track auxiliary ownership to clear orphan e2eStopped
  after mode/invalid reset; preserve user/soft/stay stops. Gate final output by
  speed too. Seeded recorded-input127-pair replay: logged56/old55/new0 holds;
  no native MPC or closed-loop claim. Prior segment/latch origin unavailable.
  Both branches704 focused tests pass including61 new cases. Raw private; no
  vehicle install. See docs/signal_departure_hold_20261019.md.


- On 2026-10-19, user selects pearl cartoon DM eyes for both C3/C4. Replace
  shared onroad camera inset with plain Widget: no video client/shader/textures
  or box. Bounded mirrored head pose is illustrative, not ocular gaze; eyelids
  use actual per-eye blink/confidence, no decorative random blinking. Preserve
  freshness/session gates plus 500ms repeated-frame guard; gray unknown eyes,
  warning/lockout and wheel fallback, alert hiding/AlwaysOnDM and RHD selection.
  No monitoring/model/control/settings/sound changes. 75 focused and 180 wider
  UI/sound tests pass (one Windows native-IPC exclusion); desktop actual-renderer
  captures cover both sizes with synthetic inputs/schematic HUD. No physical
  vehicle installation, readability or CPU/road validation. Both maintained
  branches single-parent. See docs/dm_pearl_eyes_20261019.md.

- On 2026-10-19, user confirms company/hotspot share SSID and explicitly requests
  disconnect/reconnect testing without waiting for another hotspot. App-only S3
  1.2.1 preserves pairing: separate association/IP states,30s/20s watchdogs,
  max5s failed-attempt backoff; no repeated connect during active association.
  Diagnostic suppressed-IP notification recovers in20s plus rejoin: the stack
  still had IP, so this is a state-machine fault test, not DHCP/root-cause proof.
  Sender sync protects setup from an observed local idle-off collision; local
  decoder reset invalidates TCP/reference queue. Keep2s visual idle-off.
  Production has UART S3RECONNECT, no private AP/fault hooks. Exact893088-byte app
  67c8222e passes5 forced reconnects without MCU reboot/USB errors: IP3.88-3.94s,
  authentication13.52-14.02s, forwarded stream verified17.34-20s. Host discovery
  retries within same deadline; restore1Mbps/QP28..51 while retaining bounded
  pacing/queues/CBR. Both branches60 tests+1skip; native C recovery policy and
  installer5 tests pass; download test1pass/4Windows skips. Initial100s complex
  test passes, worst full-colour~2fps then other phases~10: no universal10fps,
  hotspot/road or overnight-memory clearance. Preserve C4 model/DM processes.
  Exact final100s complex sequence passes too. Guarded C4 Git reconciliation
  retains model163840/DM163845; mixed180s includes two observed DM gaps, then
  untouched60s model1202/DM1201 consecutive valid at20.005802/20.000011Hz,
  HUD12/12 connected. Final120s UART has no disconnect/close/USB error.
  Both maintained branches single-parent; private backups/logs excluded.
  See docs/s3_reconnect_20261019.md for final observation/release status.

- On 2026-10-19, user rejects ending S3 work at parser-only correction. Native
  driver QP S_CTRL succeeds without applying ranges; pre-stream S_EXT_CTRLS
  with all-layer255/all six I/P/B limits works. S3 defaults500kbps CBR-CFR,
  QP44..51 reduce luma bursts831472B to~28KB, but full-colour noise still177KB:
  neither setting is a hard cap. Pace <=16KB chunks at125000B/s, keep three
  ordered slots/backpressure; reset3s dead-sender timer only on completed chunk
  progress. Fixed timer previously aborted active paced transmission. Retry
  authenticated UDP capabilities within existing1s deadline; legacyJPEG remains.
  Exact native/Python actual-S3 full100s sequence passes: colour noise90units/30s
  (~3fps/~982kbps), later luma/blocks~10fps, no transport error; earlier same-
  profile failures remain recorded. Guarded seven-source/native-library C4
  install and HUD-only restart, model49147/DM49149 unchanged. Actual HUD~10fps/
  280kbps/~8KB peaks, but180s observation has16/36 connected samples and ends
  disconnected. Independent568-byte sync retransmissions and S3~2s FIN persist;
  no universal radio/firmware/hotspot fix. Model/DM3601/3600 valid consecutive,
  ~20Hz; mixed HUD-state available638->704MiB does not clear overnight creep.
  Both branches59 tests/oneLinuxskip; no router/firmware change, raw private.
  Publish single-parent. See docs/s3_complex_scene_20261019.md follow-up.

- On 2026-10-19, user requests deliberately complex S3 traffic after motion-only
  dropouts on company Wi-Fi and hotspot. New boot/base68e7785c8b at~78% reproduces
  native1Mbps VBR-CFR silence:751 motion inputs/75s yield one residual unit,
  601 noise inputs/60s yield zero; raw no-network callbacks reproduce and recover
  on static. CBR gradual90s actual S3 passes~10fps, but abrupt noise produces
  831472-byte units and another fast-parser trial hits3s ordered-queue timeout.
  Withdraw CBR default candidate; no rate/firmware/router change. Post-open
  QP28/36/44 controls return success but identical output, not a validated cap.
  Retain byte-equivalent Annex-B bytes.find search: native100KB394-487ms ->
  0.212-0.228ms;831KB2.986-3.407s ->1.745-3.635ms, synthetic low-priority timings.
  Both branches52 tests/one Linux skip; guarded one-file C4 install restoresHUD1,
  model49147/DM49149 unchanged. Final180s model/DM3601 valid consecutive each
  at20.000236/20.000119Hz; first25s reconnect then31/36 connected samples,
  actual H264~10fps/~1Mbps; available692.37->689.74MiB. Bounded parked only,
  not a full disconnect/encoder/memory fix.
  Small-command/discovery failures also precede video; auto can fall back toJPEG
  after lost capability response. Old pending memory watch ended at reboot after
  322samples/1639.90s, not2h; mixed HUD states do not prove a plateau. See
  docs/s3_complex_scene_20261019.md. Raw evidence private; single-parent branches.

- On 2026-10-19, user requests HUD isolation and broad recent/native/signal
  memory review. Same C4 boot/base2d71d318: normal HUD stop90.22->84.12%; stop
  mode2 recognition and separate legacy policy observer reaches79.12%, without
  model/DM/eGPU restart. Legacy observer consumes104MiB despite idle internal
  standby, remains after SignalAssistMode0, original private flag1 backed up
  then set0 and identity-checked worker terminated. Gate its creation only for
  ready-eGPU standby; preserve warm fallback and active-internal opt-in behavior.
  This is footprint correction, not proven creeping-leak/full-warning cure.
  150 latest closed qlogs peak91%; user92% outside retained samples remains.
  Full warmed windows lose200MiB; proclogd~12.4MiB, model/eGPU broadly stable,
  Shmem+79.5MiB and smaller common-service growth, incomplete total attribution.
  Oct11 pre-WiFi109c90-91% includes377MiB signalcolord child plus103MiB legacy
  observer; current mode2 is~60MiB. Native CPU drawing60k iterations plateaus;
  not GPU/road proof. RAM logs~81MiB; do not remove watchdog heartbeat or hide
  growth by vacuuming. Observer adds bounded tmpfs/enable-state inventory.
  20min HUD-off and10min all-off comparisons include marked diagnostic windows;
  no long stability claim. Restore HUD1/mode2, retain legacy flag0:~87% snapshots,
  then180s model/DM3600 valid consecutive each20.00088/20.00138Hz; S3 still retries
  below90%. PC/C4 same H264 clips pass;8KiB chunks slower, no transport-policy fix.
  NAV42/wip43 lifecycle tests and20proclog/2Linuxskips pass. Publish both branches
  single-parent; model source not installed live. Restored-state low-priority
  observer408329 capped2h/32MiB is pending, not a stability result. See
  docs/memory_feature_isolation_20261019.md. Raw evidence private.

- On 2026-10-19, user requested applying Jetlink491cf1e USB-current protection
  after PV5 UVLO review. Port USB_ICL zero vote into Carrot's own daemon/helper,
  all transport modes, only after1.5s observed empty port and helper rechecks.
  Preserve across retries/exit; reboot clears. Omit upstream's attached-iOS
  exception because transport selection is not proof of independent power.
  Attached/unknown startup defers; missing/conflicting voter and failed helper
  are bounded/reported. No VM/role/model/deadline changes or vehicle action.
  Desktop fake-sysfs and daemon regression pass; Linux real-socket validation
  remains CI-only. UVLO+Jetson is a plausible mechanism, not confirmed PV5 cure;
  available900mA is not measured draw. Both maintained branches single-parent.
  See docs/jetlink_usb_power_20261019.md for activation and validation limits.

- On 2026-10-18, user again reports90% versus~80% after reboot. Completed2h
  capture has1412 samples/118 inventories: available421.45->375.51MiB,
  minimum326.65. Proclogd PSS14.64->52.81MiB; at10:21 private dirty rises38.62MiB
  with RSS only+0.36MiB, then plateaus. GC-induced shared-page copying reproduced
  in native isolated forks; exact live GC trigger remains inferred. Fix daemon-
  entry GC freeze before runtime resources, keeping new cycles collectible and
  parent unchanged. Separately prune exited metadata and validatePID/starttime:
  2000 native byte-identical publications retain2 entries versus old2001; PID
  reuse now refreshes metadata. Exact-main native GC private-dirty delta13.28->
  1.66MiB; desktop20pass/2Linuxskips. Nativepytest unavailable, standalone native
  assertions pass. No vehicle install/restart; old manager preimports module.
  Model/DM/UI GPU inventories unchanged, HUD lifecycle median+0.59MiB, S3 often
  disconnected. Does NOT explain all80->90%, prove Wi-Fi/eGPU cause, or establish
  long stability. Publish both branches single-parent; raw evidence private.
  See docs/proclog_memory_20261018.md. Supersedes pending2h status below.

- On 2026-10-18, user explicitly removed the Ioniq5PE-only CAN GPS restriction.
  Use actual DBC profile eligibility across Hyundai/Kia/Genesis: named0x374,
  eight bytes, two unsigned LE32 coordinates at0/32, scale1e-6/offset0. Optional
  registration covers CANFD and legacy parser paths; current legacy DBC lacks
  the profile. All CANFD configurations pass synthetic reception on configured
  bus, including late arrival; absent/incompatible profiles stay inactive.
  Preserve priority, original timestamps, motion/freeze/course checks. Nav155/
  wip134 focused tests pass with desktop OS doubles. Real driving evidence is
  still Ioniq5PE only; no vehicle install or new CPU claim. This supersedes the
  model-name restriction below. Both maintained branches, single-parent. See
  docs/vehicle_can_gps_20261018.md.


- On 2026-10-18, repeated S3 TCP failures persist after background downloads end;
  Omada has both clients associated, C4 5GHz/-67dBm and S3 2.4GHz/-71dBm.
  Remove only the Wi-Fi path's repeated10s shared-USB settling delay, preserving
  loading wait and wired policy.45 focused tests pass; selective guarded HUD
  install, no model/router/firmware change. Publish nav0adebf127c/wip2c479eaedf,
  single-parent. This improves recovery delay, not the original disconnect cause.
  User redirects C3/eGPU memory comparison to own C4:129qlogs show warmed evening
  82-83% versus morning88-89%; overall increase remains incompletely attributed.
  Native preimport comparison creates no sockets/threads; disabled HUD does not
  start a Wi-Fi sender. Same-boot600s live retry observation ends with unchanged
  ~393MiB available, HUD inactivePSS83.75-84.01MiB, active~182-186, stable oldION;
  model/eGPU PSS changes~0.1MiB, GPU inventories unchanged. No new leak reproduced
  or memory fix claimed. Some older95% samples include withdrawn diagnostic
  compilation; do not use this to dismiss earlier92%. Read-only low-priority
  observer PID273288 runs at most2h/32MiB under /data/carrot/diagnostics; result
  pending, do not claim completed stability. Concurrent60s model/DM1200/1199
  valid consecutive at19.99856/19.99491Hz, not strict>=20. See
  docs/s3_disconnect_followup_20261018.md and docs/memory_scope_followup_20261018.md.

- On 2026-10-18, user requested external-nav > phone > vehicle > device GPS.
  Ioniq5PE bus0/0x374 contains positive LE32 lat/lon*1e-6: 20 segments/1195
  original samples near1Hz. No OEM heading/fix-quality decoded; restrict profile
  to this model/validated hemisphere. Optional receive-only monitor requires
  three plausible samples, original timestamps, motion/freeze/freshness checks;
  derived >=5m course is separately valid, disabled in reverse, never north by
  default. Independent sources prevent lower-priority overwrite. Raw replay
  119551 CAN events accepts1166 fixes, rejects6 acquisition/23 moving repeats;
  829 have course. Nav188 tests pass/9 native-render skips, desktop OS doubles.
  No vehicle install/native CPU/closed-loop claim. Publish both maintained
  branches single-parent, preserving model architecture; wip also needs existing
  nav receipt/sequence handling. See docs/vehicle_can_gps_20261018.md. Raw private.


- On 2026-10-18, user reported worse signals and requested evening/morning review.
  Read-only/hash-verified213 files; actual drives10ea/10eb run087f862d81 with
  unchanged918654b8 tracker. Upper/central selectors remain OFFLINE, not the cause.
  Morning08:17:02 visible green is read, but box/ID mismatch repeatedly resets
  guard confirmation; right arrow+round green15x8 fails1.7 aspect gate. Actual
  hold persists until driver gas04.390, despite model stop distance rising~49m.
  Evening twilight near-red miss is proposal failure, not highest-row selection;
  later green confirms in~1.24–1.49s but lead bypass already removed veto.
  Measured evening9.29–12.87Hz, morning7.70–12.07Hz. New20-segment/12,492-observer
  central replay removes7 greens, changes0/20,955 nominal and0/20,951 +20ms guard
  updates, one release each; no solution or closed-loop claim. User proposes
  remembering central red housings and accepting strong same-housing transitions.
  Target whole-housing continuity/arrow separation, not brightness-only release.
  No vehicle/code/model change; publish records both branches, single-parent.
  See docs/signal_drive_review_20261018.md; raw evidence remains private.

- On 2026-10-17, user requested locationd CPU optimization, then rejected the
  small benefit and explicitly requested stopping, original code and records
  only. Trial native-result/noise-allocation optimization preserves32,625 replay
  inputs exactly and saves9.23% replay CPU; live38.63->35.24% of one core is
  only3.38 percentage points (~0.85 points averaged over cores0--3). Do NOT
  publish/reinstall the withdrawn implementation/tests. Restore all four C4
  source/native files to verified original hashes on same boot/base2ef833b2;
  guarded manager restart recreates the exited tmux session with original env.
  Original native mapping verified in locationd/paramsd. Final60s model1201/DM1200
  valid consecutive at20.000005/20.003386Hz; pose1200 healthy at20.001242Hz,
  same PIDs and eGPU active at both ends. No model/settings/reboot changes or
  road/memory/hard-deadline claim. Publish records only to both maintained
  branches, single-parent. See docs/locationd_cpu_20261017.md.

- On 2026-10-17, user requested central-priority signal improvement and historical
  validation. Offline 122 segments/56,612 observations: any-colour peripheral
  rejection removes1,035 reds; do not activate it. Preserve every red/red-history
  track and same-row green pairs: revised selector excludes503 green boxes,
  not503 labelled false positives. Development48-frame review removes33/34 clear
  backgrounds and retains7/7 visible overhead greens; seven exclusions remain
  ambiguous. These examples informed the rule, not independent accuracy tests.
  Road-only selection barely acts at low-confidence intersections; explicit
  image fallback is only a screen-position hypothesis. Paired stopped guards
  have0 changes over115,920 nominal and115,898 +20ms updates,18 releases each;
  cold per segment, not MPC/moving/closed-loop validation. Existing18.802s red
  colour gap remains.750 desktop tests pass with native Params lookup doubled.
  Keep CentralSignalSelector OFFLINE: no observer/display/control/vehicle change.
  Publish both maintained branches single-parent. See
  docs/signal_central_selection_20261017.md; raw evidence remains private.

- On 2026-10-17, user requested another live memory-leak investigation while
  ignition stays on. Same boot/base2ef833b2/selective HUD fixes: untouched580s
  retry observation returns HUD PSS75.55--75.74MiB, old ION4.75MiB unchanged.
  Then guarded HUD-only isolation runs real live renderer/native H264 into a
  packet sink (not S3) for~10min/5985 diagnostic units. Last5min PSS183.81--184.98
  MiB; bounded text cache resets, GPU240 objects/151.49MiB unchanged across140s.
  Normal close/collect drops to83.66MiB, display weakref gone, owned ION empty.
  No additional production leak reproduced or speculative code change. Earlier
  92% event remains incompletely attributed; no hours/road/S3 stability claim.
  Restore HUD1; final453.42MiB available/87.43%, S3 disconnected. Independent60s
  model/DM1200 valid consecutive each at20.0012/20.0069Hz, original PIDs/eGPU.
  Publish findings both branches single-parent. See docs/hud_memory_followup_20261017.md.

- On 2026-10-17, user reported >92% memory and clarified HUD power was cycled
  before the observed88%; user authorizes vehicle-log transfer for diagnosis,
  raw evidence stays private. Three routes/11,046 memory samples reach91%.
  Old510 graphics leaks are absent; current4.75MiB orphans do not explain it.
  Reproduce failed JPEG/H264 traceback retention until post-handler collection;
  gc alone barely returns RSS, glibc trim returns~25-33MiB after close and~9-10MiB
  after init. Collect/trim only at lifecycle boundaries, preflight authenticated
  S3 discovery before graphics, preserve TCP-after-init and concise retries.
  Twelve native injected failures reclaim all test-owned ION/weakrefs, but small
  PSS growth remains; no long plateau/full-warning fix claim. Selective two-HUD-
  file install on C4 2ef833b2, no model/control/reboot. Final model/DM60s1200/1201
  valid consecutive at20.0049/20.0025Hz; S3 still disconnected. 114 desktop tests,
  one skip. Both maintained branches single-parent. See
  docs/hud_memory_retry_20261017.md for remaining limits and measurements.

- On 2026-10-17, user requested muting signal notices with a lead and analysis
  of today's creeping/stopping. Gate all planner signal notices on current
  leadOne.status, any range, before navigation processing; preserve raw display,
  control, unrelated warnings and unconsumed notice cooldown. 724 tests pass;
  paired recorded-input replay20,384 updates changes no control outputs and
  removes42 notices (default context, not native/MPC replay). Read-only vehicle
  already runs2ef833b2/mode2. Collected/hash-verified99qlogs,17rlogs,3videos.
  11:05:20 red stop: transient vision lead32.6m opens the new2m exception for
  ~449ms; no pedal, peak0.627m/s and ~1.53m speed-integrated travel. Crossing
  traffic is visible; exact object identity unproven. This is a remaining
  regression in immediate lead bypass, NOT fixed by notice muting. 12:01 lead
  fixed4.15m but filtered stop crosses2.15m:16 hold/exception transitions.
  13:47 small0.141m/s/~0.20m movement follows actual gap opening with guard
  continuously bypassed. Do not call all creeping signal flicker or relax red
  further. Require separate validation of lead continuity/assignment and range
  stability. Publish both branches single-parent; no vehicle install. See
  docs/signal_drive_review_20261017.md; recordings remain private.

- On 2026-10-17, user explicitly requested reusing the existing stop-to-lead
  condition to bypass auxiliary red departure vetoes. Share finite positive
  leadOne range and dRel - filtered model stop distance <2m with both stopped
  handovers; 2m is relative to model stopping, not ego-to-lead spacing. Effective
  start/legacy decisions suppress hold/warning/red injection while eligible,
  including final longitudinal veto, without reporting green or granting accel.
  Preserve red memory for immediate reapplication on lead loss/range exit and
  preserve soft hold/user stop/MPC leads. Moving mode2 preparation is unchanged.
  715 desktop tests pass with native Params lookup doubled. Publish both maintained
  branches single-parent; no vehicle install or closed-loop road claim. See
  docs/signal_lead_handover_20261017.md. This supersedes prior blanket red-veto
  priority over an eligible lead, not signal recognition/green confirmation.

- On 2026-10-16, user reported repeated blank S3 H.264 output after initial pass.
  250ms queue-full shutdown magnified short stalls: retain three ordered slots,
  apply HUD-encoder backpressure with close/error checks and a3s dead-sender cap.
  This alone did NOT fix it: actual TCP timeouts and confirmed S3 idle-off remain.
  C4->S3 loses14/30 packets, PC11/15; router0/30. PC cannot connect even with HUD
  stopped. UART shows no association loss/reset/USB failures. Earlier successful
  boot selected channel6/-48dBm; failing boot another AP channel1/-68dBm. Replace
  first-match fast scan with all-channel RSSI-ranked connection; add BSSID status.
  App-only flash preserves pairing and selects channel6/-50dBm; PC detailed601
  frames/60.076s passes and user confirms restored actual C4 HUD stays normal.
  No router changes, AP lock, ongoing-roaming or general radio root-cause claim.
  Final180s UART has no close/off/USB failure;300s model/DM6000 consecutive valid
  each at19.9999977/19.9998398Hz (approximately20, not strict>=20).115 tests pass,
  one skip. See docs/s3_h264_release_20261016.md for observation/distribution.

- On 2026-10-16, user requested implementing and deploying H.264 for S3 Wi-Fi.
  Firmware1.2.0 authenticates capability discovery and keeps video chunks awake;
  C4 targets1Mbps/GOP10, preserves reference order in bounded queues, and retains
  legacy/auto-initialization JPEG fallback. PC physical simple601/60.06s and
  detailed589/60.11s pass; user confirms smooth test and normal native C4 HUD.
  AP channel/RSSI changed, so do not attribute every gain to codec. Two native
  HUD stops reclaim all six owned buffers; TCP loss reconnects in20.205s.
  Initial model/DM60s each1200 valid consecutive at20.007/20.008Hz. A separate
  300s memory watch stays connected, same PID/104FDs, PSS184.95->185.66MiB;
  synchronous smaps reads lose observer frames at exact30s boundaries and are
  not a model-rate pass. See docs/s3_h264_release_20261016.md for final clean
  frame observation, release checks and remaining Wi-Fi/long-duration limits.
  Preserve pairing; public firmware never includes NVS. Both branches single-parent.

- On 2026-10-16, user requested faster signals (20–50Hz target) and brake-lamp
  ON/OFF. Camera is20fps; no sustained20Hz signal pass. Remove packed NV12 copy
  with exact two-plane conversion; native conversion CPU drops~11–12%, wall
  varies. Count preemption/I/O in50% CPU-duty sleep, preserving unique-frame,
  freshness, detector/control and DM policies. Reject slower color prefilter
  and core-reassignment trial. Add default-OFF LeadBrakeLights, mode0 dominates:
  lazy context, bounded central lead crop, radar/vision match, turn rejection,
  display/log only, candidate/unknown (never confirmed OFF or go). Signal-first
  admission and overrun backoff; not a hard real-time deadline. Selected spatial
  screen8/10 ON and0/16 OFF proposals is development evidence, not accuracy or
  temporal validation.693 desktop tests with Params double pass. Native /tmp
  diagnostics only; no vehicle installation. Publish both maintained branches,
  single-parent. See docs/signal_speed_brake_lamps_20261016.md.

- On 2026-10-16, user reported live low-memory warning after keeping ignition on.
  Captured93.29%/241.89MiB available on the same14.5h boot; guarded HUD stop
  recovers88.68%/408.40MiB and reclaims its current6 buffers, but old510 remain.
  Comparable HUD-off snapshots2h44m apart lose24.29MiB, with no hundreds-of-MiB
  growth in surviving process PSS. Save evidence, verify selective HUD hashes,
  auto-pull off and no staged overlay, then authorized parked C4 reboot clears
  historical buffers:74.75%/910.88MiB at173s, same e9b33329e4/eGPU active.
  Recovery exceeds known GBM bytes; do not attribute all recovered memory to it.
  Initial postboot1199/1200 valid consecutive model/DM frames at19.9836/19.9852Hz
  is not a strict20Hz pass. Restore HUD with headroom guard:180s ends~82.3%/
  639.38MiB, same PID/six current buffers, S3 connected at all40–180s samples.
  HUD PSS188.00->191.19MiB is not a proven long plateau. Concurrent final60s
  model/DM1202/1202 valid consecutive at20.0340/20.0323Hz, eGPU active. HUD stays1.
  See docs/hud_low_memory_reboot_20261016.md for bounded
  HUD-restoration observation and remaining long-duration/Wi-Fi limits.

- On 2026-10-16, reproduced the remaining HUD native leak without S3: each
  post98 raylib window close retains6 ION objects/1658880bytes plus DRM/socket
  handles. Installed binary omits GBM surface/owned-FD and handoff-socket cleanup.
  Add HUD-only hash-pinned adapter for post98/post103; preserve borrowed DRM_FD.
  Native12-cycle minimal, actual renderer, post103 overlay and borrowed-FD tests
  each reclaim all test-owned buffers with stable handles. Manager preimports
  raylib: discard inherited graphics once by exec of only the HUD child before
  binding the adapter. Actual managed stop exposed another cleanup gap: mark
  context owned before asset loading and guarantee native close in finally,
  before blocking display close.54 focused tests pass; unknown binaries fail before render.
  Selective HUD-only install on vehicle e9b33329e4; no model/control/full pull.
  Final3 actual managed HUD stops each reclaim all6 objects; S3 reconnects and
  stays enabled at configured10fps (actual Wi-Fi refresh varies). Historical510 orphan objects/134.47MiB remain
  until a clean restart; no total-memory clearance or original Wi-Fi-cause claim.
  Recent S3 retries expose an older cleanup defect; introduction date unproven.
  Final model/DM60s1200/1200 consecutive valid frames at20.000010/20.000090Hz;
  S3 flag false at interval end, so Wi-Fi stability remains unresolved.
  See docs/hud_native_cleanup_20261016.md for actual-cycle verification and limits.

- On 2026-10-16, stop Wi-Fi HUD under fresh Park/inactive guard for memory/link
  diagnosis; ClusterHud stays0, networking stays on. Available memory recovers
  to501MiB, but510 orphan HUD ION objects/141004800bytes persist; not fixed.
  Isolated raylib headless init segfaults: never enable as workaround. Small USB
  commands and PC auth fail without rendering; channel6 temporarily refuses S3,
  channel1 attaches at-72dBm. After approved reset/app flash channel6 at-38dBm
  passes24 commands and150 JPEG frames/three10fps phases; later1200 frames in
  120.029s with0 disconnects and idle internal heap restored182104bytes. AP changed: no
  root-cause or long-duration fix claim. S3 firmware1.1.1 adds dim GPIO48 RGB
  states and secret-free S3STATUS UART diagnostics; GPIO38 revisions configurable.
  Pairing preserved, C policy tests/build pass; actual LED visual check pending.
  No C4 model/control install. See docs/s3_wifi_memory_20261016.md.

- On 2026-10-16, user clarified mode2 is moving gentle deceleration with no/remote
  lead; after stopping it uses mode1 exactly. Near means fixed distance, with50m
  used provisionally. Check both leads at entry/final cap; retain MPC leads and
  reject low speed/soft hold. User explicitly corrected display scope: mode0
  does NO auxiliary recognition/display/control; modes1/2 show raw recognition
  even with ACC inactive. Separate HUD ring from planner action, dim previous
  result at most2s from capture, gray unknown; never feed display memory to
  control. Do not restart the CPU tracker solely for1<->2. Collected144qlogs,
  20full segments/10,020 observer records. Evening green/lead departure is still
  held by existing guard; no blanket lead release or solved-recognition claim.
  Publish both maintained branches single-parent; no vehicle deployment. See
  docs/signal_modes_display_20261016.md for checks and limits.

- On 2026-10-15, user requested review/integration of Tesla PR551 c61d998ff8.
  Reproduced inactive phase-lead CAN/feedback and saturation defects; Tesla's
  encoded zero375 also regranted controls through the shared accel helper.
  Port the nine PR files unchanged: measured inactive angle, final feedback,
  cooperative torque blending only above25km/h with normal low-speed steering,
  output-limit-aware saturation and Tesla-specific longitudinal permission.
  Both maintained branches:199 focused tests/128 subtests pass. Three inherited
  generic disabled-angle safety cases still fail identically before/after;
  do not claim full safety suite success. Native C uses a desktop packet/forward
  ABI bridge, not MCU/vehicle validation. Publish single-parent on both branches;
  no vehicle installation. See docs/tesla_pr551_review_20261015.md.

- On 2026-10-15, user requested historical attribution of memory >80%. Read925
  retained local logs (916 own-device with memory) plus on-device qlogs. Earliest
  observed >80% is Oct10/108e, but Oct11/1095 stays73--77% with HUD+signals;
  not one proven regression date. Current DM warmup/plateau and logger sawtooth
  match earlier runs. GC retry fix reduces Python retention, but native HUD ION
  buffers persist after process death (89.6MB), and new PID accumulates again.
  Do not call memory normal/fixed or recommend process cycling as its fix.
  Expected S3 transport log cleanup published both branches; fresh-manager
  reboot verifies concise timeout lines (HUD-only restart kept cached code).
  Reboot clears old native buffers but four retries retain6.6MB again; current
  81%/685MiB available is not leak clearance. Preboot model/DM1200 frames/60s,
  postboot1199 valid consecutive each at19.974Hz, no missing IDs/fallback;
  do not claim a strict >=20Hz postboot pass. S3 still times out. See
  docs/hud_retry_memory_20261015.md; raw evidence private.

- On 2026-10-15, user's C4 Git Pull was blocked by two untracked manually
  installed eGPU helpers identical to incoming blobs; back up only those files,
  preserve unrelated build/model artifacts. Old93160a93 HUD repeatedly lost S3
  before renderer ready. Prior qlogs reach99%; same HUD PID grows168.62->528.55
  MiB RSS, +181.89MiB PSS across segments5->27. Actual failed JPEG pipelines
  remain frozen after close/collect; unfreeze releases them. Pair HUD session
  freeze with finally unfreeze/threshold restore, retaining active-frame policy.
  27 focused tests and native isolated12-cycle reclamation pass. This fixes a
  demonstrated retention path, not every system/native allocation or reboot
  cause. User authorizes parked system stop/update; verify fresh P/zero/inactive.
  Publish both maintained branches, single-parent. See docs/hud_retry_memory_20261015.md.

- On 2026-10-15, user requested public S3 firmware/install guide after confirming
  the panel wakes and turns off. S3 1.1.0 confirms sync/brightness-off, retries
  failed shutdown and reasserts idle-off; C4 offroad dimming includes registered
  S3. N16R8 / powered hub / TURZX 1cbe:0092 only. Browser installer and NAS ZIP
  preserve NVS; never distribute device flash backups or pairing keys. UART
  --auto requires a unique bridge and verifies identity. Native three-phase
  150-frame final test passes with preserved pairing; browser-native flashing
  is distinct from UART validation. Publish both maintained branches, single-parent.
  See docs/s3_release_20261015.md and tools/esp32s3_display/INSTALL_KO.md.

- On 2026-10-15, user requested MD v3 PR39087 on carrot-wip ONLY unless already
  installed. Prior selection was8d736683; new checkpoint1365126a/12864, AMDd4c7a3fc,
  pinned tinygrad02e69816/runtimec7c58622. PR changes only the big PKL; no matching
  ONNX, internal/DM and Jetson remain unchanged. Preserve retry/fallback policies;
  source-verified new runtime retains USB no-op sleep and +/-1 link-error meanings,
  so extend only the exact hash allowlist.411 focused tests/13 Web tests pass,
  8 Windows skips; Linux CI403 plus3 native-runtime tests and HTTPS empty-cache
  install/offline reuse pass on8864280c9c.
  No vehicle install or native20Hz/driving claim. See docs/md_v3_20261015.md.

- On 2026-10-15, user requested explicit tmux error/retry visibility after
  repeated eGPU investigations. Add bounded stderr [eGPU] lifecycle events with
  PID/monotonic time, saved failure cause/classification, attempt/limit/backoff,
  waiting reason, probe-ready/handover, actual first live publication and stop
  reason. Preserve all retry/validation/model policies; never write diagnostic
  text to the worker stdout protocol.179 focused tests pass; no vehicle action.
  See docs/egpu_persistent_rejection_20261015.md.

- On 2026-10-15, identified the persistent Ioniq 5 PE block from actual NAS
  diagnostics: pinned90970e01 reports AMD failed with +1 during input upload.
  Its usb_reap latches LIBUSB_TRANSFER_ERROR=1; old classifier recognized only-1.
  Both branches now classify exactly +/-1 only for that verified runtime, with
  previous-boot/hash/artifact/smoke validation for old rejections.175 tests and
  the exact recorded traceback probe pass. The failing734634 predates Oct15
  timing changes. Device wall clock was stale; do not assert recorded21:05 as
  incident time. Physical USB root cause remains unknown; no vehicle install.
  This supersedes the earlier unknown reporter cause below; numerical migration
  is a separate correction. See docs/egpu_persistent_rejection_20261015.md.

- On 2026-10-15, a Mountain Dew report remained rejected after reboot. Current
  wip lacked nav's previous-boot numerical-rejection migration; four positive
  replay cases fail before the port and pass afterward. Port only that migration,
  preserving branch model/runtime and per-frame policies. Keep identity, fresh
  boot, artifact verification and new smoke checks; unknown/integrity failures
  remain blocked. Both web branches deny ineffective compile-restart on rejection
  and offer a bounded matching historical failure download. Original reporter
  failure/commit is still unknown; no vehicle action or USB root-cause claim.
  See docs/egpu_persistent_rejection_20261015.md.

- On 2026-10-15, Carnival225-28 on0e647cd2 has a visible moving-to-stop corner
  born in-lane, excluded from L1 and outside-history/45m CUT-IN L2. Prior Oct14
  fallback is inactive, not a demonstrated regression. Add measured braking L2
  only with current confident lanes/vision,350ms lane/braking/physical history,
  actual speed decline and integrated range-rate agreement; preserve front/SCC
  primary and ordinary CUT-IN. Broad cruising association was rejected. All
  102 logs/502 labels: prior499 rows identical in modes1/2/3; failures11/10/13,
  predecel0/0/1 and208 unverified remain. Three new cases pass. All122,090 mode1
  frames have unchanged L1; only6 Carnival and7 reviewed Azera L2 samples differ.
  Carnival first66.35m/video16.602s, only6 samples:1.45s before replay front or
  about1.3s before recorded front. Tighter obstacle input is not MPC/closed-loop
  braking validation; the later evidence gap remains.1230 Windows tests pass,
  vault36 pass/4 skips. Publish both maintained branches, single-parent, verify
  automatic NAS image/page/replay; no vehicle action. See
  docs/carnival_in_lane_braking_20261015.md. Recordings remain private.

- On 2026-10-15, the user requested allowing S3 Wi-Fi HUD up to10fps while eGPU
  is active. Its live rate reader inherited the wired USB5fps cap. Give only the
  Wi-Fi reader a10fps cap, preserve lower configured rates and direct USB policy.
  Parked HUD-only restart reports9.8-10.0Hz; model/DM each1200 consecutive valid
  frames in60s, no process restart or fallback.32 focused tests pass on both
  branches. This is host refresh, not optical panel FPS. See
  docs/s3_wifi_egpu_investigation_20261015.md.

- On 2026-10-15, the user required normal model output at20Hz and requested
  upstream NAV n16 afbf2e547e / AMD52205044 (checkpoint96244b1f/12800). It changes
  only the PKL; runtime d3f09c9/90970e01 and old Jetson ONNX are unchanged. Pin
  the separate NAS n16 package on carrot-nav; preserve wip's model selection.
  Shared eGPU fixes yield200us after1ms in this exact runtime's previously no-op
  USB sleep, retaining FIFO54/core7 after lower-priority/core trials failed20Hz.
  Full-response deadline150ms, bounded failed-worker kill/reaping plus ownership
  lock, fresh-frame fallback and startup-only internal inference warmup/reset
  replace the ~3s stale fallback. Stopped-worker probe reaches internal output
  in718ms with106ms capture age; this is not fault-time20Hz or root-cause proof.
  Final native300s has6000/6000 consecutive valid model/DM frames at20.0002Hz;
  no fallback, S3 connected. Later USB link counter remains1->1, not zero.
  Nav298/wip257 focused tests pass. User authorized parked restarts/install. See
  docs/egpu_n16_stability_20261015.md for final validation and remaining limits.

- On 2026-10-15, deeper direct-eGPU analysis confirms all three fault snapshots
  were USB4-1/5Gbps, active with autosuspend off. Outstanding output_read used
  ~95–99% main-thread CPU; worker FIFO54 and DM FIFO5 share CPU7, with DM CPU
  sharply reduced during stalls. Pinned90970e01 has no-op USB sleep and zero-time
  libusb polling; older AMDSignal yield tests do not cover it. Polling/starvation
  is a supported failure-path hypothesis, not the initial GPU/bridge root cause.
  Parent close can add2s; no runtime/model change or eGPU restart performed.
  Parked retry permission pending. S3-only TCP disconnect recovers in9.217s
  without process restart, model/DM601/600 valid updates in30s. Offroad Wi-Fi
  association differs from HUD output gating. See docs/s3_wifi_egpu_investigation_20261015.md.

- On 2026-10-15, S3 home Wi-Fi delay improved after an approved single-AP
  channel1->6/20MHz change: 35% loss/217ms mean to no loss/6.7ms after removing
  the temporary AP lock. C4 had no pairing file; saved the existing key privately.
  Defer S3 TCP open until renderer readiness to avoid its2s idle timeout; notice
  new registration during USB wait.30 focused tests pass; native parked HUD runs
  typically9-13Hz, model/DM600/601 valid updates in30s with original PIDs. Physical
  panel/road validation is separate. Three new Oct14/15 NAV-RL eGPU output-read
  timeouts cause~3s model gaps and~3s-old first fallback; underlying cause remains
  unresolved. No eGPU/model/control change. Publish host fixes to both maintained
  branches, single-parent. See docs/s3_wifi_egpu_investigation_20261015.md.

- On 2026-10-14, the upper/lower signal-group trial fixes supplied qualified
  observations but not actual departure: 43,090 historical planner inputs at
  nominal/+20ms and 20 recent segments show no output changes; Santa Fe encoded
  165-frame replay still has zero releases. Keep UpperSignalGroupTrial OFFLINE;
  production guard/tracker remain unchanged. Fresh neural comparison gives
  68/73 box-eligible images versus rules47, tiles70; tiny green cores10/37 or
  tiles19/37 remain weak. Neural also fails identity/release at recorded timing.
  No retraining or vehicle change. Next target is learned whole-housing/lamp
  recognition with encounter-separated labels, not another live rule relaxation.
  Publish offline tools/tests/findings to both maintained branches, single-parent.
  See docs/signal_upper_group_trial_20261014.md; raw evidence stays private.

- On 2026-10-14, Carnival 222-1 on 0245e76f shows late front arrival and a
  stopping-path tail rejecting visible stationary corner 1193. Add missing-L1
  measured L2 only with confident actual inner lanes, stopping context, stable
  corner history and current visual agreement. Do not relax ordinary path/L1
  gates. Replay selects 11 frames at 74.32m, about0.57s earlier, not closed-loop
  stopping validation. User also requested screen + one short sound for an
  unselected, vision-missing, stable front/corner stationary pair: TTC<=4.8s,
  range<=120m, active longitudinal only, 500ms confirmation and encounter/cooldown
  suppression. Existing100 logs/497 labels are identical in modes1/2/3; existing
  failures11/10/13 and208 unverified remain. All119,689 prior mode1 outputs match;
  no advisory fires, so real positive performance is unproven.1176 wip tests pass;
  two new Carnival cases pass all modes. Publish both maintained branches and
  verify automatic NAS replay deployment; no vehicle action. See
  docs/carnival_stopped_car_20261014.md; recordings stay private.

- On 2026-10-14, Elantra route311 segments3/10 confirms86->88% memory use.
  DPathRadarD's lifetime Cap'n Proto builder leaks replaced list/error storage:
  restore a fresh builder each update, preserving controller history and fields.
  532 tests pass;2,399 recorded-input frames serialize identically.72,000 real-
  payload updates grow old RSS23.02MiB, fixed0.086MiB then flat (accelerated PC,
  not an hour of vehicle operation). Actual radar RSS grows3.31MiB across~8min;
  loggerd grows36.86MiB and remains unexplained. Do not claim the overall88%
  issue solved. Publish both maintained branches, single-parent; no vehicle action.
  See docs/elantra_memory_20261014.md; recordings remain private.

- On 2026-10-14, the user requested recovering uncommitted completed work and
  an explanation before publication. The pending October 3 changes are NNFF
  startup-notice retry, a default-OFF search-only NNFF setting, and a common
  120 ms temporary-steering warning presentation delay. Publish separately to
  carrot-nav and carrot-wip with single-parent commits after current checks.
  The user explicitly requested deleting the failed parked-blinker experiment:
  remove its uncommitted safety hooks, helper and tests; retain only historical
  findings. Do not reinstall or revive that experiment. See
  docs/uncommitted_work_recovery_20261014.md. No vehicle deployment is included.

- On 2026-10-12, 10a5 on nav ac1da01591/mode2 reproduces a real green held by
  a tiny sole red anchor and zero moving preparation after small night lamps
  repeatedly lose IDs. Add a two-housing red-to-green release: each anchor needs
  independent red history and fresh 700ms green, with no forward red conflict.
  Night-only pending-red templates and unique >=0.9 image correspondence retain
  small red identity through bounded motion; do not relax green/daytime rules.
  512 tests pass; prior 43,090-frame guard summaries match at nominal/+20ms;
  3,347 prior image comparisons have unchanged fresh colors/green boxes. New
  replay releases the reviewed green hold; image replay requests preparation
  5.60s earlier for only0.9s, cap about-0.19m/s2. Not sustained braking or a full
  stop; no vehicle install/native timing/closed-loop claim. Publish to BOTH
  carrot-nav and carrot-wip, single-parent only. See docs/signal_a5_followup_20261012.md.

- On 2026-10-12, the user reaffirmed that corrections must be committed and
  pushed to ALL maintained carrot-* branches unless explicitly excepted. This
  supersedes the earlier wip-only signal scope. Current remote targets are
  carrot-wip and carrot-nav; do not recreate retired branches or modify other
  contributors' namespaced branches. Port both signal preparation cadence and
  night red-group corrections to nav, preserving its navigation/model/runtime
  choices. Keep every new commit single-parent, preserve unrelated local work,
  and distinguish branch publication from vehicle installation and road validation.

- On 2026-10-12, the user requested solving the failed night-red preparation.
  A separate night contract now requires 2–4 persistent compact red lamps with
  compatible road-direction support, NOT a bounded distance or stop-line target.
  Same-ID current-red templates bridge a direct core <=500ms without renewing
  it. Night capture freshness is350ms; missing pair evidence is inactive with
  <=350ms confirmation retention, and fresh forward green cancels. Only night
  geometry erodes road edges by0.3+2*std (std<=1m); measured housing policy stays.
  Mode2 alone actuates; keep CPU/DM protection and original ONNX. 492 tests pass.
  Nine-minute replay enters once6.10s before original stopping, for1.1s to target
  -0.27m/s2; +20/+100ms still enter, +250ms rejects. Prior4329-input regression
  adds no entries. Not closed-loop improvement or guaranteed stop: identity loss
  and applicability remain limitations. No vehicle deployment; read-only vehicle
  remains carrot-nav135020d1. Work remains carrot-wip, single-parent only. See
  docs/signal_night_group_20261012.md and private2026-10-12-night-geometry archive.

- On 2026-10-12, the latest 10a4 evening drive has 1,063 fresh-red observer
  outputs but zero moving preparation: every confirmed red box is a night core
  or template, not a measured housing. Preserve confirmation across repeated
  accepted samples ageing beyond 200ms, for at most 450ms from capture; output
  remains inactive, and fresh new evidence/context/gap/session checks still win.
  448 focused tests pass. Recorded-input replay of 10,276 planner samples and
  +20ms delay still gives zero entries, as does an offline night lamp-ray/height
  experiment: road confidence and broad/truncated range remain blocking. Do not
  connect the failed night candidate, pretend inferred width is metric housing
  size, or claim better stopping. No vehicle deployment/model changes. Work only
  on carrot-wip with single-parent commits; preserve the separate nav checkout.
  See docs/signal_night_prepare_20261012.md and private evidence archives.

- On 2026-10-12, SignalAssistMode adds the requested live0/1/2 selection on
  carrot-wip only:0 auxiliary OFF,1 display/alerts and stopped-red departure veto,
  2 also conditional red preparation toward-0.5m/s2. Default0; old production
  enable files cannot bypass it. Mode2 uses CPU housing evidence alongside either
  driving model; preserve DM protection. Mode changes reject pre-activation
  observations;0 clears the auxiliary veto without issuing go. Native rebuild
  after pull is required for the new Params key. The user requested all signal
  trial content on wip and SINGLE-PARENT commits going forward, superseding the
  trial-only correction. Leave old topology/ref alone; no parallel trial changes.
  Range audit finds6 observations of a real red outside3.5m, all with blinker on;
  close signals mostly fail boundary confidence, not proven lateral exclusion.
  See docs/signal_color_experiment_20261012.md for validation and limits.

- On 2026-10-12, after correcting branch mistakes, the user superseded the
  earlier trial-only instruction and explicitly requested ALL carrot-signal-shadow
  contents integrated into carrot-wip. Preserve existing wip radar/font fixes.
  Continue ONLY on carrot-wip with linear, single-parent commits; no merge
  commits or parallel signal-branch development. Leave historical topology alone.
  This includes the retrained Mountain Dew eGPU selection8d736683 and its pinned
  runtime, while keeping internal/DM models and Jetson selection unchanged.
  Add SignalAssistMode:0 fully OFF,1 display/alerts and red departure veto,
  2 additionally gentle red stop preparation. This supersedes old per-file enables.

- On 2026-10-12, the user clarified that traffic-light geometry must allow
  space on both sides of the ego lane. The opt-in stop preparation now expands
  each inner lane boundary by3.5m, clipped by reliable road edges with0.3m inward
  clearance. Check original source agreement before expansion. This provisional
  search region is not signal-to-lane assignment. The3348-observation screen
  restores lateral/height support for3 observations of one real red signal;
  only1 passes the unchanged full25-140m distance-interval requirement, and none
  passes all color/context/temporal gates. Wider margins also widen distance
  uncertainty; do not claim measured range or earlier braking. 193 focused tests
  pass. Default OFF, no vehicle deployment. See docs/signal_color_experiment_20261012.md.

- On 2026-10-12, the user requested edge/lane XYZ geometry for red preparation.
  Remove position input/range constraints; use confident inner lanes or road
  edges, intersect when both reliable, and never extrapolate. Correct the new
  runtime pose reader to actual XYZMeasurement fields (previous adapter failed
  closed). 187 tests pass, including a real Cap'n Proto pose. Full-rate-context
  screening of3,348 retained observations gives9 new usable lane corridors but
  zero qualified candidates/entries. Exact frames confirm real red lamps among
  lateral rejects: do not call these false-positive removals or claim improved
  braking. Signal mounting need not align with the ego lane. Keep OFF; no vehicle
  deployment. See docs/signal_color_experiment_20261012.md and private road-geometry
  archive for assumptions and negative results.

- On 2026-10-12, the user requested red pre-deceleration before model stopping.
  Add default-OFF per-device stop_prepare_enabled and state6 e2eStopPrepare:
  confirmed measured red housing, calibrated pose/road-edge/path geometry,
  no lead or driver override; final acceleration cap ramps0.25m/s3 to-0.5m/s2.
  Release on missing/changed evidence, preserve model-stop handover and stronger
  braking, and reuse trafficSignChanged audio once with cooldown. Remove only
  visible signal track numbers. Geometry ranges are assumed, not metric truth.
  184 desktop tests and1,200 default-OFF target comparisons pass. Screening3,348
  retained night/morning observations yields zero qualified entries: do not claim
  better stopping or activate from this result. No vehicle deployment. See
  docs/signal_color_experiment_20261012.md and private stop-prepare archive.

- On 2026-10-12, during the color experiment, the user prioritized avoiding
  false green over missed detections, accepted rejecting turn-time readings,
  and suggested pose. Offline rotation variants now reject green before tracker
  confirmation, immediately remove old confirmed green and preserve red history.
  Existing red start latch holds through unknown; old green never releases it.
  Steering+speed avoids treating a stationary -39.5-degree wheel as rotation.
  Preferred pose experiment uses calibrated livePose yaw, required validity,
  uncertainty and separate arrival/sample freshness; no permissive fallback.
  Four-way3348-frame replay: pose gates898 observations with zero fresh/confirmed
  green outputs, retains the stationary real green;108 tests pass. Counts are
  not accuracy and LED/reflection false greens remain. Both variants stay
  offline, no vehicle deployment. See docs/signal_color_experiment_20261012.md.

- On 2026-10-12, the user requested a signal correction experiment. Add
  default-OFF offline conservative_green HSV38-90 consistently across housing,
  day/night seeds and templates. Exact-frame paired replay of13 full videos and
  3348 observations reduces morning green candidates5608->581, not an accuracy
  metric. Selected development boxes remove61 replayed background greens;
  21 newly reviewed frames keep37 visible green lamps and reject29/36 backgrounds.
  LED text/reflections remain; one motion-blurred real night green is lost.
  Only one of two live red miscrops reproduces green in encoded pixels.
  Guard color-confirmation probe differs from live release and is not control
  validation. 84 tests pass;21 default-OFF image results match prior code.
  No deployment, model training or live enable; keep DM GPU/start-guard policy.
  See docs/signal_color_experiment_20261012.md and its private evidence archive.

- On 2026-10-11, user requested the latest signal camera observer with both
  internal and retrained eGPU models, parked switching and performance checks.
  Integrate the already deployed 42760 signal/display revisions into this trial;
  retain its newer comparison/assist-OFF policy and preserve 7f3bfcd7 model/runtime
  selection. The old October 10 assist-ON snapshot is historical, not the current
  requested configuration. New camera neural output remains display/log only.

- On 2026-10-11, the user selected upstream 6f4c0faf eGPU on this
  carrot-signal-shadow branch only, for testing before a combined promotion.
  Wip publication 03142df861 was reverted by b09ae3ddad; wip keeps Cinque v3.
  Use retrained Mountain Dew 8d736683/12864, AMD 256f2178, isolated tinygrad
  d3f09c9b and verified NAS package comma4-big-mdm-8d736683. Adapt byte-addressed
  buffers while retaining prior dtype-bearing buffers. Empty-cache HTTPS
  install and offline reuse pass; preserve startup delivery before build/manager.
  Public ONNX catalog now has old 870a4823 but no matching 8d736683. Jetson
  stays Cinque v2; internal/DM models and control/validity/warp policies stay
  unchanged. No physical GPU, first-boot or driving validation is implied.
  See docs/mdm_retrained_20261011.md. Keep the existing signal experiment scope.

- On 2026-10-12, the user explicitly corrected the branch scope: current
  signal experiments belong ONLY on carrot-signal-shadow, not carrot-wip.
  Remove the five experimental commits5a80605d61,3f537bc13f,6df4f6296f,
  df51eed7fb,4bc5307d0b from wip by a normal corrective commit; preserve the
  trial branch, prior deployed helper/DM fixes and unrelated work. Future
  signal experiments/settings/validation are trial-only until explicitly promoted.
  Wip runtime/tools are restored byte-for-byte to85d97b3160. No vehicle action.

- On 2026-10-12, the user requested collecting unseen night/morning logs and
  evaluating signal size/height/road-edge filtering, analysis first. All52
  completed segments/169 source files are locally SHA256-verified. Morning CPU
  observer emits6792 fresh green candidate samples,6011 from day_color_core;
  reviewed branches/sky pass hue38-105. Two still-red signals receive green
  through tiny/cropped housings and adjacent cyan sky. This is not just UI hold.
  In73 selected labels, conservative geometry removes8/62 background candidates
  and neither red miscrop; an exploratory narrower-hue pixel test removes61/62
  and both miscrops but is not a validated detector or night regression test.
  No runtime/settings/model change or deployment. Prioritize sky rejection and
  complete housing/lamp alignment; road edges are supporting evidence, not lane
  assignment. Keep DM GPU protection. See docs/signal_morning_false_green_20261012.md
  and private .analysis/archive/2026-10-12-day-signal/ for evidence and limits.

- On 2026-10-11, the next drive exposed signal QCOM GPU contention with DM:
  parked A/B/A gives DM 10.6-10.8 Hz with neural GPU versus 20 Hz with CPU;
  priority15 also fails. This supersedes eGPU-implies-QCOM eligibility below.
  Auto AND explicit QCOM now use CPU comparison whenever DM or Driver View
  needs the internal GPU; never disable DM or use camera failure as permission.
  Preserve DM policies and external/internal driving-model selections. Latest
  drive neural observations at 2.33-2.67 Hz reset identity on every >250 ms gap.
  Display revision4 extends UI-only memory to two seconds from capture, unique
  same-housing unknown-ID carry without renewing old color, dim/~ previous and
  immediate new color replacement. Ten-phase replay reduces visibility dropouts
  146-162 to14, not recognition accuracy. Stopped red guard stays650 ms, warning
  ON and moving assist OFF. 163 desktop tests pass, one Linux-only skip.
  See docs/signal_dm_flicker_20261011.md for native verification and limitations.

- On 2026-10-11, the user explicitly requested red automatic-departure blocking
  AND one warning sound. Add separate default-OFF start_guard_enabled, fresh
  observation transport and stopped-only veto for both observer backends. Keep
  old moving assist OFF. Red needs two samples/150 ms; green same red-anchored
  housing needs three/700 ms with no competing forward red. Unknown/stale and
  observer restart never grant green release. Stop-only freshness is 650 ms
  for measured GPU latency; old moving-assist 200 ms stays unchanged. Gas
  overrides with 10 s cooldown. Final shouldStop/vTarget/aTarget and ACC mode
  enforce the veto; audioRefuse is once per blocked stop's departure request.
  264 checks pass, one skip. 43,090-frame nominal/+20 ms replays block both
  1095 red departures; reviewed-red green releases are zero, but green holds
  remain. Forward ROI is not lane association and detection can still fail.
  New MDM stays trial-only; auto chooses QCOM neural with eGPU, lightweight
  CPU tracker with internal model. Both sustain ~20 Hz parked; internal+QCOM
  co-load falls to ~8 Hz and is rejected. See docs/signal_start_guard_20261011.md
  and docs/signal_gpu_dual_model_20261011.md for evidence and device status.

- On 2026-10-11, the user redirected the new upstream 6f4c0faf eGPU model
  to carrot-signal-shadow for testing before a combined promotion. Revert the
  just-pushed 03142df861 model/runtime change from carrot-wip; wip keeps Cinque
  v3. Retrained Mountain Dew 8d736683 and its d3f09c9 runtime belong only on
  carrot-signal-shadow until the user approves promotion. Its verified NAS
  package is comma4-big-mdm-8d736683. The public ONNX catalog now includes old
  870a4823, but not 8d736683; keep Jetson Cinque v2 and internal/DM models.

- On 2026-10-11, the user explicitly requested connecting the new neural
  signal detector to the vehicle, engine-off camera testing and CPU/QCOM GPU
  timing comparison. Add opt-in neural_enabled dispatch in signalcolord, a
  display/log-only VisionIPC worker, hash-pinned artifacts and explicit CPU/QCOM
  backends. Preserve original ONNX/x/v and assist OFF; no control transport.
  Default remains existing observer unless explicitly selected. QCOM uses the
  existing tinygrad runtime, fixed-shape JIT and synchronous readback; no hidden
  CPU fallback. 130 desktop tests pass, one skip. Vehicle offroad/noOutput and
  runtime inventory were read, but intermittent SSH timeouts interrupted model
  upload. GPU speed/parity, new live inference and forced camera/model co-load
  remain unvalidated and must not be called installed or activated. Last checked
  vehicle HEAD fc7588d67a contains only the earlier display-continuity deployment.
  Resume private scripts/data in .analysis/scratch/2026-10-11-signal-live/ after
  connection recovery. See docs/signal_neural_live_20261011.md.

- On 2026-10-11, the user requested holding prior signal display results and
  combining upper ROI, neural detection, fast tracking and high-resolution crop.
  New 26-segment data has 5,714 observations at2.71--4.99 Hz, median gap250 ms
  and result age183 ms. Display revision3 remembers candidates up to800 ms from
  capture, marks them dim/~ previous, immediately replaces new red/green and
  never renews old color from unknown/repeated data. Camera/session failures reset
  it. This supersedes display-only no-hold policy; control freshness stays200 ms.
  Offline pinned neural+tracking on381 new frames reduces PC mean work100 to33 ms;
  faster search after loss removes a150 ms green reacquisition delay in that case.
  Dark-light loss/arrows remain unresolved. ROI NV12 copying is implemented, but
  native full-resolution camerad access, dynamic path ROI and GPU inference are
  not connected. New neural reference remains offline, original ONNX/assist OFF
  preserved. 123 related tests pass, one Linux-only skip. Vehicle install guards
  offroad/inactive Park; see private deployment.json for live activation status.
  See docs/signal_continuity_20261011.md. Keep recordings private.

- On 2026-10-11, the user requested the best distant/fast/accurate signal
  recognition approach, including upper-path ROI and overlapping frames. Offline
  pretrained Autoware YOLOX-s on 73 selected boxes improves IoU>=0.5 coverage
  from rules 49 to whole-frame 63, upper ROI 68 and two tiles 70; this is not
  exhaustive precision or vehicle timing. A separate MobileNet classifier still
  misses arrow combinations and returns unknown on dark real-green frames.
  Five-frame averaging retains old red across a green transition even after
  alignment. Prefer native-pixel ROI, neural detection, tracking and fresh lamp
  evidence; dynamic ROI/full-resolution/vehicle integration are not implemented.
  Logs confirm OS04C10; code downsamples 2688x1520 to1344x760 and has a full-res
  placeholder, whose safe per-frame access remains unverified. Preserve original
  driving ONNX and assist OFF; no vehicle changes in this investigation.
  See docs/signal_detection_strategy_20261011.md; keep all raw evidence private.

- On 2026-10-11, the post-overlay 1096/1097 drive contains 22 collected segments.
  Helper observations run 3.23--4.93 Hz; median result age is 178 ms and
  2,345/5,345 gaps exceed the 250 ms color-confirmation limit. Track 1267
  keeps identity but never confirms 13 raw green observations after red.
  Display expiry and red-history qualification also cause hiding/unknown labels.
  User requested installation before departure: display-only revision 2 uses
  current color R?/G? for unconfirmed candidates, R/G for matching confirmation.
  Preserve freshness/lost-track gates, original ONNX and assist OFF; no memory
  hold or control timing change. 68 focused tests pass, one Linux-only skip.
  See docs/signal_display_drive_20261011.md; keep all recordings private.

- On 2026-10-11, the user requested signal candidate boxes on the USB
  camera image and vehicle installation. display_enabled opts into a separate
  bounded tmpfs display endpoint; comparison's experimental observer supplies
  R/G/? boxes and track IDs. Use the road camera's actual image rectangle,
  reject wide/replay/3D overlays, expired/lost tracks and reused camera buffers.
  Display age is <=350 ms with <=250 ms/five-frame camera skew; control freshness
  stays 200 ms. Installed 64151b60ff with revalidated/comparison/display ON and
  assist OFF, original ONNX unchanged, existing camera mode 2. This supersedes
  the prior vehicle-code-unchanged status only for observation/visualization;
  the candidate remains unapproved for control. Parked verification saw 501
  valid consecutive model frames at 20.01 Hz, 501 plans, 25 renderer updates,
  an open USB device and unchanged process PIDs/control transport. 425 desktop
  tests pass, one Linux-only skip. Physical panel/road accuracy remain distinct.
  See docs/signal_usb_display_20261011.md; keep captures and telemetry private.

- On 2026-10-11, accumulated signal replay tested 37 segments / 15,422
  images and 43,090 planner updates. The opt-in candidate combines housing/core
  proposals, image-supported 500 ms identity retention with unchanged 250 ms
  color continuity and 200 ms freshness, and explicit producer-red-history reuse.
  Five nominal false-start windows are blocked, but added-latency trials still
  fail acquisition; 1094-10's new green release lacks visually verified green.
  Eight isolated parked camera-timed sequences improve nominal holds/releases
  but 1093-6 loses acquisition with +20 ms. Earlier dusk green coverage regresses.
  Do not enable this candidate for control. revalidated_enabled is only an
  experimental opt-in name, default OFF, with separate assist_enabled required.
  Vehicle remains c115ce4, original ONNX, comparison ON and assist OFF; no vehicle
  code/settings changes. 360 tests and production/prototype parity pass, not
  perception or closed-loop validation. This is hand-written OpenCV, not neural
  retraining. See docs/signal_revalidation_20261011.md. Keep raw evidence private.

- On 2026-10-11, Ioniq 5 PE 1095 segments 65/66 show two red-light
  departures without gas while original x/v changes produce trafficState green.
  Both legacy and daytime shadow detectors recorded red; current c115ce4 vehicle
  uses original internal ONNX with assist OFF and comparison-only publication.
  Same-recorded-input planner replay blocks both departures with either observer,
  but delaying daytime arrivals by 20 ms loses both holds: fresh observations
  miss stop-time acquisition and consumer confirmation resets across gaps.
  Sequential dual-engine timing penalizes the second result. No confirmed green
  tracks in this drive; manual overrides prevent continuous green-release proof.
  Do not treat replay as vehicle-response validation or enable failed candidate.
  No vehicle/model/control changes in this investigation; CPL is not supported
  as the remedy by these images. See docs/signal_1095_red_departure_20261011.md.
  Keep raw logs and captures private.

- On 2026-10-11, the user authorized installing the new signal detector for
  live comparison recording, with the same pushed code on the vehicle. Add
  explicit per-device daytime_comparison_enabled: one camera copy, independent
  legacy/daytime trackers and separate signalTrackingShadow/DaytimeShadow logs.
  In comparison mode never publish either engine to the control transport;
  install with assist_enabled=0. Missing opt-in preserves legacy operation.
  Keep original driving ONNX/x/v, CPU duty/affinity and freshness limits. The
  failed daytime candidate is authorized for observation only, not braking/go.
  329 related desktop tests pass, including actual worker logging/no-publish.
  Use guarded Park/inactive installation and verify commit/model/log identity.
  See docs/signal_live_comparison_20261011.md; keep vehicle evidence private.

- On 2026-10-11, the user demanded actual corrections and validation of the
  remaining daytime signal miss and latency failures. A compact colored-core
  plus dark-bar trial fixes the reviewed morning underpass red-to-green case,
  but full 23-segment replay exposes a new retained stop request at green in
  1094-8 after selected-track loss. Do NOT promote this daytime detector into
  the live worker: SignalTracker(daytime_cores=True) is analysis-only; default
  construction preserves legacy proposals with equivalent compute optimizations.
  10,631 trial observations match the clean port; 459 final default/trial image
  comparisons and 324 related tests pass. Park-only camera-timed stored-image
  workload reduces >200ms results from12/150 to0/107, but this is the rejected
  daytime candidate's timing, not a guarantee for the default/live pipeline.
  Keep 200ms freshness, same-track release, original ONNX/x/v and opt-in policy.
  Vehicle production remains b80db2c97d; only an isolated test folder was used.
  Validation was performed and partially failed, not left unperformed. Preserve
  failed evidence privately; see docs/signal_day_latency_fix_20261011.md.

- On 2026-10-11, the user requested latest-drive signal transition training and
  validation using lamp brightness/color changes plus original ONNX x/v. Three
  offline logistic probes were actually fitted; x/v reduced reviewed red abstention
  but did not improve held-out-encounter green detection. Original driving ONNX
  and vehicle files/settings remain unchanged; learned weights are analysis-only.
  Fix the helper's 125 ms confirmation/cadence mismatch, count consecutive color
  samples, retain bounded identity after a late result, and transport same-ID
  producer green history (>=400 ms, >=3 samples) to avoid a second missed streak.
  Keep 200 ms final freshness, 250 ms camera-gap expiry, default OFF, original
  x/v and normal departure gates. Recorded-input replay releases both known
  night holds and reaches normal departure states; 318 tests pass. Extra delay
  still loses red acquisition, and daytime housing proposals merge into dark
  background. No device deployment or vehicle-response validation is implied.
  Keep footage, labels and weights private. See docs/signal_transition_training_20261011.md.

- On 2026-10-11, first post-assist night/morning drives confirm a helper
  regression: two visible green transitions remain hold_through_unknown until
  gas/inactive override. Native stopping-function reconstruction is green on
  69/13 overlapping held frames; not a full vehicle counterfactual. Tracker
  confirmation restarts above125ms while44.1%/51.2% of real gaps exceed it.
  Same103 observations yield0 green at recorded times vs24 at artificial100ms;
  this diagnoses timing, not a deployable fix. A208ms stale result also wipes
  red identity before green; morning visible-red housing proposals are missed.
  23 driving segments,161 source files/2.21GB SHA256 verified;27,380 valid model
  results. Existing internal ONNX hash unchanged, eGPU and Jetlink inactive.
  Vehicle stays b80db2c97d with assist ON; analysis changed no vehicle settings.
  Recommend disabling assist pending timing/identity/day-detector corrections
  and both green-release/red-false-start regression validation. Parked readiness
  and old replay were insufficient; do not claim the helper is road-validated.
  Keep raw evidence private. See docs/signal_assist_followup_20261011.md.

- On 2026-10-10, after successful parked installation, user requested bringing
  the signal experiment into carrot-wip. Imported signal camera observation,
  causal tracking, optional stop assistance, offline tools and investigation
  documents from e3dc031730. Keep per-device opt-in default OFF; the user's
  installed b80db2c97d vehicle has it ON. CANFD zero-aReq/no-retry is already
  present here as2608792bdd and must not be applied twice. Original driving
  ONNX/x/v unchanged; no failed trained model is promoted. Red hold survives
  unknown, same-track green only removes the constraint, gas overrides with
  10s cooldown. Moving red uses plausible original model distance and existing
  lead/turn/speed gates. This is not lane/arrow association or guaranteed stop.
  All300 focused observer/tracker/assist/CANFD tests pass (Windows Params stub,
  OpenCV4.13). Prior parked checks belong to the signal branch; no carrot-wip
  vehicle installation or closed-loop validation is implied by this promotion.
  Preserve unrelated local edits. See docs/signal_assist_trial_20261010.md.

- On 2026-10-10, RAV4 route 0d segments 5-9 on e7987ed confirmed an
  onroadEvents cadence regression: healthy event-change bursts exceed the 1 Hz
  tracker's upper bound and the continuous readiness gate interrupts steering.
  Check event receipt/validity/liveness without fixed-rate rejection; retain
  periodic-input checks and the separately requested startup-only latch in
  7ceee11642, which includes this correction. Lateral selection alone still
  needs active cruise or AlwaysLateral. All five minutes have cruise inactive;
  no Panda TX rejection or new CAN errors. The long segment 6-7 inactivity is
  not fully explained by event cadence; live setting changes are not captured.
  166 focused tests pass; recorded-input readiness matches all 11,201 examined
  decisions in segments 5/8 after warmup. No physical steering validation.
  Keep incident data local. See docs/rav4_steering_20261010.md.

- On 2026-10-10, the user clarified that the Sonata startup fix must apply
  only until FIRST readiness, never reblock during operation. This supersedes
  e7987ed0fd's continuous readiness checks and repeated PID/curvature resets.
  controlsd/card now latch readiness once per process lifetime; disengagement,
  reengagement and later bad inputs do not rearm it. Nominal geometry is startup-
  only; measured curvature seeds the first lateral activation only. Restore
  existing torque reset behavior. Hyundai camera-SCC waits only for its first
  steering TX template, preserving the bounded first CAN command. Keep existing
  runtime safety, limits, longitudinal policy and firmware unchanged. 241 focused
  tests, 5,969 recorded-input frames and 6,000 post-startup control frames pass;
  the latter exactly match pre-fix 5479d1279a outputs/PID/ratio with input health
  changes and reengagement. Replay is not vehicle-response validation. Keep raw
  incident data local. See docs/sonata_92_startup_steering_20261010.md.

- On 2026-10-09, after trying Mountain Dew 870a4823, the user requested
  returning carrot-wip's eGPU model to Cinque v3 (892fc3a1, AMD e758b96d,
  isolated tinygrad d5e17c93). This supersedes the MDM selection below, not
  the completed branch consolidation. Retain shared HUD/camera/startup/UI
  fixes, MDM format compatibility, internal/DM models and Jetson Cinque v2.
  Do not recreate retired branches. A user-facing model selector was discussed
  as a possible follow-up, not implemented. See docs/mdm2_20261008.md.

- On 2026-10-09, the user requested full integration of `carrot-mdm2` into
  `carrot-wip` and deletion of the local and remote `carrot-mdm2`/`carrot-mdm`
  branches. `carrot-wip` now selects Mountain Dew v1 checkpoint 870a4823,
  AMD model e20cde17, with the existing pinned runtime and NAS mdm2 package URL.
  This supersedes the branch-only restriction below; do not recreate the retired
  branches. Keep the newer wip HUD/camera recovery, DM notices and GV70 fixes.
  Internal/DM models, Jetson Cinque v2 and control/validity policies remain
  unchanged. Model compatibility CI follows carrot-wip. See docs/mdm2_20261008.md.

- On 2026-10-08, the user confirmed PR #39047 commit 4bfb534063 for `carrot-mdm2`,
  starting from carrot-wip ca8f553d1e. The previous bea3fd4 remains carrot-mdm.
  Pin the new e20cde17 AMD model and 870a4823/12864 metadata checkpoint on this
  branch only; upstream's commit subject says 1284 but the file says 12864.
  Keep the 9d0446a4 tinygrad runtime and MDM compatibility adapter. The matching
  870a4823 ONNX is absent from the public export catalog; Jetson stays Cinque v2.
  Do not label this a new official MDM v2 or claim Jetson MDM support. Preserve
  internal/DM models, control, validity and C3 warp policy. Include the inherited
  boot selected-model delivery gate and core4 USB cluster placement.
  See docs/mdm2_20261008.md for artifact identity and validation limits.

- On 2026-10-05, the user clarified that instructions such as "작업해" or
  "진행해" include committing and pushing the completed task unless explicitly
  instructed otherwise. Commit only the task's changes; preserve unrelated work.

- On 2026-10-05, the user requested an offline clock floor after pull/reboot,
  before building. AGNOS startup reads local HEAD's committer timestamp before
  dependency/Params/main builds; only an earlier clock advances to commit+1s.
  Log and verify correction; failures enter existing startup recovery. Preserve
  later clocks, NTP/GPS, file mtimes, caches and Cython/SCons behavior. 26 focused
  desktop tests pass; device clock setting and native builds remain unvalidated.
  This does not establish the cause or cure of intermittent native build errors.
  See docs/build_time_floor_20261005.md.

- On 2026-10-05, the user approved a distance range for holding extra following
  headroom. Define D as ego speed times base TF plus configured stop distance,
  excluding extra TF. Preserve existing hold at <=1.2D; smoothly reduce its
  envelope/rise rate and restore recovery strength through 1.2-1.5D; at >=1.5D
  recover at the existing level rate even for a stopped/opening lead. Use the
  same rule in live state and MPC prediction. Preserve new-lead entry, level-5
  bypass, physical obstacles, base TF, stopping logic/limits and the J20 trial.
  299 focused tests pass; recorded-input reference replay reduces one approach's
  extra margin from 1.916 to 0.142 m, not a vehicle stopping-time/clearance result.
  Closed-loop comfort and clearance remain unvalidated. Keep incident data local.
  See docs/longitudinal_gap_hold_band_20261005.md.

- On 2026-10-03, the user explicitly approved adding core7 to C3/C3X main UI
  onroad affinity: cores0,1,2,3,6,7 with SCHED_OTHER/nice19 for all UI threads.
  This supersedes the earlier core7 exclusion for this UI. C4 stays core6;
  offroad returns to cores0..3. Check each big core independently; preserve
  model/DM, control/camera, IRQ and USB cluster policies. An allowed mask is
  not a CPU quota or parallel rendering and may concentrate UI work on core7.
  Device affinity/FPS and model/DM impact remain unvalidated. See
  docs/camera_core5_trial.md.

- On 2026-10-03, the user requested a manual compatibility option for intermittent
  cluster warnings: HyundaiCanfdClusterDirectTx defaults OFF on every vehicle,
  including EV6. In CAN-FD CAMERA_SCC only, enabling it at startup selects the
  legacy direct host-TX path for 0x161/162/1e0/1ea/200 via Hyundai flag bit 27
  and Panda safetyParam 2048. Preserve other control FIFOs/reuse, allowlists,
  relay protection and the default RX-paced path. This explicitly permits
  independent cluster TX only when selected; no automatic RX timeout fallback,
  vehicle-specific default or live switching. Reboot and updated Panda firmware
  are required. 543 focused/settings/Wiki/firmware-identity tests and F4/H7
  builds pass; actual warning resolution and physical timing remain unvalidated.
  See docs/canfd_cluster_rx_forwarding.md. Keep incident data local.

- On 2026-10-03, Tucson `0000030c--adf522a321--4` showed unnecessary left
  steering while passing a transporter. Actual speed stayed near 104 km/h
  while the model velocity trajectory fell to about 36 km/h; lane MPC remained
  active because the old end/start 70% test missed whole-trajectory collapse.
  The user requested diagnosis through correction. LaneModelSpeedGuard now
  also requires model starting speed >=70% of measured speed, retaining the
  original future-deceleration gate and continuous one-second reacquisition.
  Preserve model paths/speeds, MPC tuning, actuator limits and angle handover.
  26 focused tests pass; same-input target replay reduces initial left peak
  about 79% with fallback around 6.33 s. Small-angle MPC reconstruction matches
  logged mode decisions and incident curvature closely; this is not native
  acados or vehicle-response validation. Shadow versus transporter influence
  on the original model output remains unresolved. See
  docs/tucson_30c_left_steering_20261003.md.

- On 2026-10-03, the user selected existing combined handover mode 3 as
  standard for Hyundai/Kia/Genesis angle control and removed the selector.
  CarController always uses mode 3 inside ANGLE_CONTROL; SteerHandoverMode
  registration, catalog/menu and runtime reads are removed. Saved values no
  longer affect behavior. Preserve the combined algorithm, thresholds, targets,
  angle/CAN limits, torque-control paths and touch/DM. Internal helper variants
  remain for comparisons; diagnostics still identify mode 3. 83 steering tests,
  45 settings tests, 25 Wiki tests and 6,000-frame old-mode-3/new CAN equality
  pass on desktop with Windows Params storage substituted. This promotion is
  not a new retry fix or vehicle-response validation. See
  docs/steering_handover_20260930.md.

- On 2026-10-01, Ioniq 5 PE `000005d3--54fb087f33--21` on eb58e6d7
  confirmed live handover mode 3. The reporter clarified first-curve inside
  positioning and insufficient turning at the street end after 35 s; this
  supersedes interpreting the complaint as vibration/catching. First-curve
  authority is full and angle tracking close; path/target and unwind timing
  need investigation, without declaring the driving model at fault. First
  0–10 s also has roughly 10 Hz original-MDPS
  column-torque oscillation with ceiling 250 and no pressed detection. In the
  tight left turn after 35 s, command reaches the existing 175-degree limit,
  then repeated torque-based override drops authority to 25; at 39.125 s actual
  wheel 51.7 versus target/command 147.1 gives 95.4 degrees error. Mode 3 stays
  waiting during those drops. Exit capture/recover then hits the raw-force veto;
  Panda TX echoes confirm 44-to-25 in 7.1 ms, followed by bounded return until
  42.79 s. No CAN/steering/model fault or decoded warning-vibration request.
  Torque/contact signals do not prove driver intent; the source of full-authority
  oscillation and physical remedy remain unresolved. Analysis only; do not infer
  that faster handover alone fixes it. See docs/ioniq5_5d3_steering_20261001.md.

- On 2026-10-02, after the native CPU experiment and Ioniq 5 PE before/after
  logs, the user explicitly approved promotion to `carrot-wip` and deletion of
  the remote `carrot-native-cpu` branch. Keep the tested Cython radar statistics/
  path projection and CAN extraction/packing kernels, Python comparison/fallback,
  strict floating-point build flags and backend timing diagnostics. Preserve
  radar algorithms, history, thresholds, validity, counters and CPU placement.
  The discussed trajectory prefilter is deferred and must not be included.
  Ioniq 5 logs confirm native activation and core5 mean 77.7 -> 70.9%, but input
  workload differs; same-input replay matches all 2,400 radar frames with 30-31%
  lower PC compute time. EV9 overloaded mode-3 native vehicle behavior is still
  unvalidated. Maintain native x86/ARM CI and the shared NAS replay build.
  See docs/native_cpu_experiment_20261002.md.

- On 2026-10-01, Casper EV `00001e75--ace5ac2325--9` confirmed SCC-only mode 0
  with every SCC lateral measurement zero. The user requested always using the
  measured SCC object in SCC-only modes and ignoring unreliable SCC lateral
  position. Modes 0/-1 now use SCC longitudinal range/speed directly, then the
  existing probability-qualified vision lead without an extra dPath gate when
  SCC is absent. All SCC matching excludes its lateral coordinate; it cannot
  establish geometric path occupancy. Mode 2 retains low-speed longitudinal
  vision matching and independently corroborated SCC L2; mode 1 excludes SCC
  and mode 3 retains front-first/SCC fallback. Web replay restores the recorded
  source policy instead of forcing mode 2. Original mode-0 replay loses L1 on
  30/1,199 frames with SCC and strong vision; corrected replay loses none and
  uses vision on all 45 SCC-absent frames. Replay is not vehicle-response
  validation. See docs/scc_longitudinal_lead_20261001.md.

- On 2026-09-30, the user approved the handover revision and then explicitly
  selected torque-ceiling-only rapid recovery: keep target angles and existing
  angle limits unchanged, raise the ceiling faster for small error and slower
  for large error, with no angle-error entry gate. This supersedes the earlier
  captured-angle/offset-blending design proposal below. Mode 1 combines effort
  and error levels/trends with tolerance, paused increases and gradual error-only
  withdrawal; strong renewed force still yields quickly. Modes 2/3 use limited
  early capture then low-force confirmation and continuous error-dependent rise.
  Active experimental transitions own the total ceiling, so legacy max() cannot
  bypass their rate; preserve independent legacy history, mode 0 and live polling.
  88 focused tests and 6,000-frame mode-0 CAN/angle equivalence pass. Recorded-input
  schedules are not vehicle response or steering-feel validation. See
  docs/steering_handover_20260930.md for constants, replay and limitations.

- On 2026-09-30, the handover follow-up review uses both angle-error and driver-
  effort trends for mode 1, with tolerance and paused/gradual withdrawal for
  ambiguous error growth, retaining fast yield for strong renewed driver effort.
  For rapid release, onset angle error is an initial transition condition, not
  a delayed small-error permission gate. Offline prototypes avoid ff7's short
  46-to-25 withdrawal and schedule earlier limited offers, but unchanged-input
  replay cannot establish vehicle response. The existing max(legacy, extra)
  ceiling defeats bounded recovery; any implementation must coordinate total
  authority and reference transition while preserving mode 0 and actuator limits.
  This review changes no production code. See
  docs/steering_handover_ff6_ff7_20260930.md for evidence and unresolved cases.

- On 2026-09-30, Ioniq 5 PE ff6 segments 2/3 and ff7 segment 1 on b8a8a532
  confirmed live handover mode 2→3 but delayed recovery after torque release.
  Low-force confirmation can let angle error exceed the two-degree fast-recovery
  gate; other releases miss arming/deadline conditions. No rapid recovery is
  reconstructed in these windows. Legacy repeated-override ramps reach three
  seconds; ff7's last release waits 520 ms then ramps for three seconds. One
  short convergence offer is withdrawn 46→25 in about 12 ms on error growth
  despite decreasing force. This may explain a tactile discontinuity but is not
  proof of the user's exact felt moment. Touch-release edges arrive later and
  are not demonstrated to be a faster cue. No controller change was requested
  or made during this analysis. See docs/steering_handover_ff6_ff7_20260930.md.

- On 2026-09-30, the user requested original-RX-paced forwarding of Hyundai
  CAN-FD CAMERA_SCC cluster 0x161/162/1e0/1ea/200 from bus2 to bus0. Consume
  allowed host copies into independent latest-value caches; use each stock RX
  counter and recompute CRC, including byte-2 8-bit COUNTER for 8-byte 0x200.
  No independent send without RX. Missing/expired host (150 ms) returns stock;
  invalid original frames pass unchanged and invalidate the cache. Preserve
  allowlists, relay protection, non-camera paths and existing control FIFO/reuse.
  Latest-value sampling supports differing rates but can coalesce transient
  displays and delay changes until next RX; freshness bounds host arrival only.
  348 tests, 36,120-frame replay, 285,594 unchanged control comparisons and
  F4/H7 builds pass. Wire timing, vehicle warning resolution and display/chime
  behavior remain unvalidated. Requires updated Panda firmware. See
  docs/canfd_cluster_rx_forwarding.md.

- On 2026-09-30, the user requested live SteerHandoverMode for Hyundai/Kia/Genesis
  angle control: 0 preserves legacy/default, 1 offers bounded recovery using
  continuous driver effort and angle-error trends, 2 confirms abrupt force release
  before faster recovery, and 3 combines them with release priority and no summed
  gains. Poll every 0.5 seconds; only actual mode changes reset experimental history.
  Keep legacy recovery state independent, steeringPressed boolean, torque-control
  vehicles, touch/DM and angle/CAN limits unchanged. Effort is unbounded above 2;
  the offer ceiling 80 is not physical torque or a proven tactile notification.
  Reversal, rising force, error and invalidity withdraw added authority. Mode 0
  matches the prior controller in a 6,000-frame input replay; synthetic/CAN tests
  do not establish closed-loop driving or driver consent. A prolonged zero crossing
  remains ambiguous. See docs/steering_handover_20260930.md for tests and limits.

- On 2026-09-29, the user selected IMU-based suspected-impact detection at 1.5g
  horizontal acceleration, with a visible/audible warning, ten seconds to cancel
  by touching anywhere, then OpenpilotEnabledToggle=false and manager DoReboot.
  Compensate gravity and mounting angle using fresh valid pose/calibration;
  require two fresh samples within 30ms. aEgo is supporting context only.
  Unseen/frozen UI cancels the transition; preserve takeover alert precedence.
  Block control including AlwaysLateral during reboot, preserve normal volume,
  and use the existing bounded reboot sound helper. Saved OFF persists until
  manually enabled; reboot interrupts recording. No incident file protection or
  upload is implied. The 1.5g threshold, drop/rough-road rejection, physical
  display/audio and actual vehicle reboot remain unvalidated. See
  docs/impact_dashcam_20260929.md.

- On 2026-09-29, the user expanded the Carrot Web auto-update reboot sound request
  to ordinary reboots. Use the stdlib-parent common/reboot.py helper for hardware,
  manager, main Web tools and startup recovery: existing prompt.wav once before
  reboot, separate audio child, four-second timeout, saved volume/mute respected.
  Audio failure must not block reboot. Keep update eligibility and recovery policy
  unchanged. Raw OS/factory-reset/standalone-recovery-web commands are not hooked.
  Desktop tests do not establish physical speaker/reboot behavior. See
  docs/reboot_sound_20260929.md.

- On 2026-09-29, the user requested one onroad readiness sound at the first
  engageable state (no NO_ENTRY event), preferring an existing sound. Use
  prompt.wav once after 0.5 seconds of initialized, non-passive, onroad, healthy
  CAN/service readiness and after current alerts finish. systemReady is sound-only
  and lowest priority; preserve warning precedence and normal user/ambient volume.
  The latch lasts for selfdrived's onroad process lifetime. Desktop tests do not
  establish vehicle speaker/timing validation. See docs/system_ready_sound_20260929.md.

- On 2026-09-29, Ioniq 5 PE C4 ff1 segments 0/2 on 250f14ed showed startup
  DM inference/model readiness delay and a separate Jetlink 97.28 ms roundtrip
  causing one model input skip and transient downstream invalidity. Expected
  process PIDs and all camera frame-ID sequences remain continuous; this is
  not evidence of a process crash or sensor capture loss. The user requested
  hiding an absent Jetson: a fresh waiting report is now quiet before modeld's
  first report, with READY restored on healthy connection. Preserve fresh model
  errors, active-session conflicts and stale-link errors. Physical display and
  the underlying isolated latency remain unvalidated. See
  docs/jetlink_ff1_investigation_20260929.md.

- On 2026-09-29, after two GV70 camera-side warning recurrences with unknown
  cause, the user authorized blocking the observed stock-cluster popup and
  requested checking its sound. Scope suppression to GENESIS_GV70_1ST_GEN
  camera-SCC, lateral-only control, HDA_InfoPUDis=3 with the observed camera
  FCA_SYSWARN=1/VALUE63=15 signature and no decoded MDPS/SCC fault or separate
  popup/sound request. Modify only the outgoing cluster copy; retain raw CAN,
  camera state, actual control and other fault/hands-off alerts. Both logs have
  HDA_LFA_WrnSnd=0 and openpilot alertSound=none; popup-associated chime is an
  inference, not confirmed audio causality. Replay removes all four observed
  popup frames; physical display/sound suppression remains unvalidated.
  See docs/canfd_feedback_counters.md. This supersedes the earlier recommendation
  to leave this popup unchanged pending root-cause diagnosis.

- On 2026-09-29, the user clarified that DM's 20-second standard hold starts
  only when surrounding moving traffic appears after an absence. Additional
  vehicles during occupancy do not extend it. Camera monitoring during the hold
  uses stock timing/detection/inputs, expires prior grace and suspends experimental
  resets; camera-unavailable timing stays 15/30/45. Then experimental criteria
  resume, but occupied surroundings cannot earn the empty-road bonus. Retain
  accumulated warnings/lockout and the two-second observation dropout retention.
  No forced warning for attentive drivers. See docs/dm_traffic_hold_20260929.md.

- On 2026-09-29, the user approved the C4 DM inset immediately right of D:
  84x84 at (382,144), leaving 10px before the right strip. VISION moves above it;
  confidence-dot travel returns to full height. C3 placement is unchanged.
  DM event stage1 is visual-only; stage2 (first audible) has final PCM gain
  >=0.7, and stage3 (final) always uses 1.0 regardless of user/ambient volume.
  Match event identity and sound together so navigation sharing the WAV retains
  normal volume. Desktop PCM/UI tests and synthetic rendering do not establish
  physical-device loudness or readability. See docs/dm_onroad_preview_20260928.md.

- On 2026-09-28, the user requested live DriverMonitoringMode changes. Poll
  typed Params every 0.5 seconds in the existing DM dispatcher; ignore the retired
  CARROT_DM_MODE startup latch. Preserve elapsed awareness, calibration, traffic
  hold, warning counts and lockout. A real mode change ends previous interaction
  grace and the forward-attention streak; an unchanged read must preserve them.
  Shorter budgets may immediately trigger warnings; toggling is never attention
  or a lockout reset. See docs/driver_monitoring_dm2.md for desktop validation.

- On 2026-09-28, the user superseded the Ioniq 5 PE-only touch restriction:
  Hyundai/Kia/Genesis CAN-FD uses original ECAN STEER_TOUCH_2AF by received
  profile, without a vehicle-name whitelist. Require the named DBC/address/size,
  existing layout/checksum/status/counter and freshness checks. Discover late
  arrivals with optional registration only after reception; do not add missing-
  hardware CAN faults or populate/modify ADAS TX caches. Address 0x2AF alone
  is insufficient. All 37 configured CAN-FD platforms pass synthetic parser
  tests; physical evidence remains Ioniq 5 PE only. See docs/driver_monitoring_dm2.md.

- On 2026-09-28, the user authorized clearing DM lockout after confirmed parking:
  valid/fresh Park, raw zero speed, standstill and disengaged/inactive status for
  one continuous second, in both modes with or without camera. Filtered speed
  may have only <0.01 m/s settling residue. Speed-only or engage OFF/ON resets
  are excluded. Keep stock policy.py unchanged; selfdrived persists fresh DM
  lock/release transitions so a cleared saved flag cannot relock on DM restart.
  Desktop tests do not validate actual parking. See docs/driver_monitoring_dm2.md.

- On 2026-09-28, the user requested a manual DM switch triggered by three
  distinct physical vehicle CANCEL presses,
  each separated by a release, within three seconds. Held/repeated packets, BT
  CANCEL and automatic-control CANCEL echoes do not count. Another received
  non-CANCEL button event, invalid/stale state, input-stream gap or timeout resets
  progress. On 2026-09-29, the user removed all gear and speed restrictions:
  every gear and standstill are eligible, and gear or speed changes alone do not
  reset progress. Ambiguous stock-ACC speed-button echoes conservatively reset
  progress because they cannot be distinguished from a physical intervening
  press. The
  cancel-echo filter correlates carControl requests rather than confirmed CAN
  transmission, so a physical CANCEL overlapping that 150 ms window may be
  conservatively ignored and must be pressed again. Hyundai/Kia/Genesis
  openpilot-long bypasses this filter because its controller does not transmit
  CANCEL buttons from that path even though the internal request level can stay
  high; stock-long and other platforms retain the filter. Its paired-release
  suppression expires after 0.5 seconds; an interleaved physical press/release
  can therefore require one additional press without causing a false disable.
  The gesture turns DM off only for the current ignition session. The later
  2026-09-29 revision also retains DriverMonitoringEnabled as a persistent,
  default-on switch exposed only through Carrot Web search. It is intended for
  absent or failed DM cameras; recommend leaving it on, and explain that turning
  DM off may violate applicable laws or driving requirements without claiming
  universal illegality. The next ignition-on or manager/device restart clears
  only DriverMonitoringSessionDisabled; a saved Web OFF stays off until the
  user manually enables DriverMonitoringEnabled again. File/QR backups and
  file/QR/profile restore paths exclude DriverMonitoringEnabled, including
  values in older backups; old backup downloads are filtered too. Resetting all
  settings may restore the default ON value. Persistent OFF must be selected
  locally on each device. Disabled DM
  stops the model during normal onroad operation and gates alerts, monitoring
  force deceleration and lockout while retaining a neutral state heartbeat.
  Driver View may run the model only for face preview while enforcement remains
  neutral. Keep DriverMonitoringMode and CarrotVisionEnabled independent;
  DisableDM remains migration-only. Desktop tests do not establish vehicle
  validation. See docs/driver_monitoring_dm2.md and both localized DM guides.

- On 2026-09-28, the user authorized automatic Git update/reboot after failed
  builds or manager startup, waiting through network loss. The launcher owns a
  standalone recovery display and releases its build lock before recovery Git.
  Retry after 30 seconds; automatic reboot requires a newly applied commit, so
  the same broken revision cannot reboot-loop. Keep the manual Git pull/reboot
  button, current branch/upstream, dirty-file protection and shared repo lock.
  No hard reset, normal onroad update action or AGNOS-policy change is implied.
  Graphics failure has a stdlib-only update fallback. Desktop tests/renders do
  not validate physical C3/C4 touch or device reboot. See docs/startup_recovery.md.

- On 2026-09-28, the user requested original Ioniq 5 PE wheel touch in DM,
  explicitly preserving existing ADAS transmission. ECAN 0x2AF raw bytes now
  feed separate CarState.steeringTouch; torque-based steeringPressed and TX
  remain unchanged. Six historical segments verify the receive layout/checksum
  and counter, not physical-contact ground truth or current vehicle validation.
  Accept the lowest reported touch level 1; raw TOUCH1/2 ranges overlap and must
  not become an unvalidated baseline-plus-one threshold. No-camera modes accept
  fresh held contact; camera mode 1 accepts only release-to-contact edges, never
  indefinite grace from holding or reconnecting. Camera mode 0 stays stock.
  Unknown, stale, malformed or frozen-counter data grants no touch credit;
  terminal alerts remain. Scope this empirical profile to Ioniq 5 PE until other
  vehicles are verified. See docs/driver_monitoring_dm2.md.

- On 2026-09-28, the user revised DriverMonitoringMode after the initial DM2
  implementation. Mode 0 keeps stock camera behavior, but unavailable-camera
  interaction timing is now 15/30/45 seconds. Mode 1 uses the same interaction
  timing, doubled only on a verified empty straight road. New moving traffic
  removes the empty-road bonus for 20 seconds. Camera mode 1 uses 2x stock vision
  timing, 4x on a verified empty road, and 20% head-pose tolerance relaxation.
  The user explicitly selected a full interaction grace: fresh control/BT input
  resets monitoring and defers camera warnings for 45/90 seconds before its
  warning clock starts. This supersedes the earlier two-second credit and
  protected-distraction debt restriction; detection thresholds remain unchanged,
  but sleep/eye/phone warnings are also delayed. Confident forward attention for
  two seconds resets the camera clock without renewing interaction grace.
  Terminal alerts and lockout remain; no input or context change clears them.
  Camera absence AND failure automatically use interaction monitoring, with
  recovery preserving progress; do not add a manual camera-installation setting.
  Stock policy/dmonitoringd files stay unchanged. DisableDM is migration-only;
  CarrotVisionEnabled is independent. These are requested experimental timing
  choices, not statutory limits or device/driving validation. See
  docs/driver_monitoring_dm2.md and both localized DM guides.

- On 2026-09-28, the user requested ordinary Git storage wherever possible to
  eliminate this branch's Git LFS bandwidth dependency. All seven remaining
  LFS pointers were converted to byte-identical Git blobs; bundled models and
  the legacy updater are below GitHub's per-file limit. Do not reintroduce LFS
  tracking or setup pulls. Existing NAS model delivery stays unchanged, and
  historical refs are not rewritten. See docs/lfs_to_git_20260928.md.

- On 2026-09-28, the user approved C3/C3X main UI onroad affinity cores0,1,2,3,6
  with SCHED_OTHER/nice19, superseding core6-only for tici/tizi. C4/mici stays
  core6. Apply to all UI threads; offroad returns to little cores, and onroad
  C3 keeps nice19 during big-core unavailability. Cluster/core7, camera/control/
  model/radar and IRQ policies are unchanged. Casper logs on a3278c04 measured
  UI15.54/14.68Hz with camera20Hz and substantial UI runnable wait; this is
  pre-change evidence, not validation of the new mask. Affinity does not pin
  one whole frame or guarantee little-first placement. See docs/camera_core5_trial.md.

- On 2026-09-28, the user requested a single Windows installation ZIP and a
  minimal Korean guide: extract, run 01, run 02, insert the finished card.
  Follow-up requires bilingual stage introductions, approximate durations,
  exact response instructions and brief safety guidance; brevity must not
  remove backup/write-in-progress cautions or Jetson shutdown and power
  disconnection before card insertion. Label the link "설치파일 받기".
  Present Korean first with English underneath on a separate, visually secondary
  line. Use clear stage headings, spacing and a styled offline HTML guide; never
  interleave Korean and English with slash-separated sentences.
  Keep hashes, portable dependencies, USB-C patching and readback automatic;
  do not restore manual Python/Etcher/hash/hotfix steps to the default guide.
  The package prepares a patched file before writing, preserves the published
  base image/runtime/model and confirms the selected USB card before erasing.
  PC preparation and disk-guard tests do not establish physical-card writing
  or first-boot validation. See docs/jetson_windows_installer_20260928.md.

- On 2026-09-27, the user requested full integration of `carrot-jetlink` into
  `carrot-wip` and Korean-first public installation/release instructions. The
  complete Jetlink history through b9950442ca is merged; do not treat it as an
  independently maintained vehicle feature branch or recreate older experiments.
  Keep the existing internal model, AMD Cinque v3 selection, AGNOS and validity
  policies unchanged. Jetson uses its separately pinned Cinque v2 contract and
  signed f2b22dc host release; merging vehicle code does not promote a new host
  runtime/model or justify another image rebuild. Public host sources remain in
  ajouatom/carrot-jetson and images on NAS. PC offline SD patch first-boot and
  integrated vehicle driving/C3 checks remain distinct from prior parked C4
  trials. See docs/jetson_wip_integration_20260927.md and the linked Korean guide.

- On 2026-09-24, the user requested AGNOS updates without per-update approval:
  automatically download/install, wait and retry transient network failures,
  then reboot and continue normal startup. Both startup UIs now start the
  updater without consulting saved confirmation. Keep Wi-Fi setup accessible
  during retries, prevent duplicate workers, and retain image verification,
  inactive-slot installation and fatal-error handling. This does not change
  the required OS image/version or authorize weakening startup compatibility.
  See docs/cinque_v3_integration_20260919.md for behavior and validation limits.

- On 2026-09-24, the user requested cleanup of accumulated root `.tmp_*`
  analysis work. Local archives and an index are under
  `.analysis/archive/2026-09-24/`; they are private, ignored working data,
  not Git-tracked documentation or a remote backup. Use
  `.analysis/scratch/<date>-<task>/` for new temporary analysis, captures,
  dependency installs and Wiki staging instead of new root `.tmp_*` paths.
  At task completion, retain useful findings/reproduction evidence with an
  index in `.analysis/archive/`, then remove reproducible caches and scratch.
  Keep durable conclusions in the relevant tracked investigation document.
  Archived scripts may contain old relative paths; restore their original
  layout in scratch and adjust paths before running them. For radar lead
  validation, pass `--cache-dir .analysis/scratch/radar-validation-cache`
  explicitly to avoid the tool's legacy root cache default. Never include
  local captures, settings snapshots or credentials in commits.

- On 2026-09-24, parked C4 exposure A/B/A on original bt1 reproduced isolated
  driver-camera gaps of 95.671/95.653 ms when switching OS04C10 exposure
  2298 -> 2309. CSID hardware timestamps also gap by 95.677/95.656 ms;
  both other streams stay near 50 ms. Four historical isolated wide gaps have
  the same near-limit exposure-byte crossing and three-frame command offset.
  Grouping exposure/gain writes with manual delayed group-0 launch completed
  600 s / 12,000 frames per camera without a >75 ms gap (maximum57.112 ms).
  A separate brightness trial verified commands affect actual image statistics.
  Camera-only A/B/A had stale model IPC and does not establish model validity;
  a separate 600 s normal-AE/DM/eGPU run after reboot had 12,000 camera/model/
  pose/DM messages each, no invalidity or model skips, camera max57.540 ms and
  accelerometer/gyro max ages34.973/35.796 ms. DisableDM restored to2. Parked C4
  validation does not establish loaded driving or C3 behavior.
  No thresholds, exposure limits, priorities or model behavior are weakened.
  This hazard predates September19; the recent frequency change and BT causality
  remain unproved. f8d--3 is a distinct low-exposure IFE error-signalled fence,
  not a wait timeout, and is not shown fixed by grouping. Radar work did not
  spike before either incident type. The bt2 OS trial remains separate and has
  not been installed. See docs/os04c10_exposure_investigation.md.

- On 2026-09-23, Ioniq 5 C4 `00000594--abf5912e57--7` on 1fbfe331 reproduced
  a 102.044 ms wide-camera BOOT_TS gap with consecutive raw-derived frame and
  request IDs, one skipped model input and about 304 ms invalid pose inputs.
  BOOT_TS is sampled in kernel SOF handling, not an independent sensor clock;
  do not claim a physical sensor or UI cause from this log. Separately, startup
  expected a 25 ms driver offset although bundled Panda still drives all FSIN
  channels in phase from TIM1. Driver staggered_sof is now false, retaining
  the strict startup tolerance and all runtime validity/scheduling policies.
  Passive SOF/receive timing logs are bounded to one per second per camera.
  The startup fix is not a demonstrated fix for the later driving gap; C3/C4
  target validation remains required. See docs/camera_sof_gap_20260923.md.

- On 2026-09-23, Group1 video/CAN comparisons showed reversed front lateral
  coordinates on one Tucson and one Sportage, but normal left/right on a
  Staria; another Sportage was inconclusive. Do not infer upside-down mounting
  or automatically invert a whole model/group. The user approved RadarTrackFlip:
  default normal, manually invert frontRadar yRel/yvRel per vehicle at the next
  onroad start. Preserve SCC/corner/vision and scheduling. liveTracks records
  radarTrackFlipped; replay must avoid double inversion and preserve recorded
  leads. NAS recorded/normal/flipped choices are analysis-only. See
  docs/radar_track_flip.md for offline verification and vehicle-validation limits.

- On 2026-09-23, the user approved the parked display-placement candidate:
  onroad main UI core6 and USB cluster core7, both SCHED_OTHER/nice19;
  offroad both return to cores0..3 before big-core power saving. This supersedes
  the UI-little placement below. Keep camera/control/model/radar priorities and
  placement unchanged. Apply the display policy to all workers, including the
  software encoder child. USB render/encode/controller rate is fixed at10 FPS,
  or5 while UsbGpuActive; removed ClusterHudLiveFps/ClusterHudCoreMode and legacy
  FPS/core environment overrides must not restore custom placement/rates.
  DM-enabled parked UI6/cluster7 measured core2/6/7 means61.7/77.6/85.2%, UI19.77Hz,
  road/wide max48.73/49.02ms, no camera/model/DM gaps or pose/CAN invalidity.
  Core7 still briefly reached100%; C3, loaded driving and actual ignition-off
  hotplug remain unvalidated. Isolated device syscalls verified nice19 and
  core6/7-to-little restoration for threads and a child under comma credentials.
  See docs/camera_core5_trial.md for comparisons and limits.

- On 2026-09-22, the user reported near-idle core6 and busy cores4/5 after
  camera reservation and requested balanced placement. Whole-core /proc/stat
  and deviceState, including background work, confirmed core4 about91%.
  Earlier selected-process CPU sums did not establish total core headroom.
  New parked C4 A/B/A trials place controlsd/selfdrived together on core6
  FIFO53 with camerad SCHED_OTHER. Keep planner/radarcan core4 FIFO51,
  card core5 FIFO53, radard core5 FIFO51, model/DM core7, and UI little/normal.
  This supersedes the camera-exclusive and control-core4 placements below.
  Both-controls trial core4/5/6/7 means were59/63/54/48%; camera road/wide max
  rose to47.261/49.151ms while planner work max fell to8.613ms and radar input
  age max to13.360ms. No model/pose/CAN failure occurred. Core4 still briefly
  reached100%; parked timing is not proof of loaded driving or C3 behavior.
  Follow-up temporarily enabled DM:90s yielded1804 valid DM frames with no
  DM/driving-model skips or pose/CAN failures, whole-core means61/71/46/69%,
  road/wide max51.370/52.838ms. DisableDM was restored to2 afterwards.
  Preserve priorities and validity thresholds. See docs/camera_core5_trial.md.

- On 2026-09-22, after three parked C4 grouping comparisons, the user approved
  leaving camerad/camera IRQ on core6, moving card to core5 FIFO53 with radard
  FIFO51, and moving planner to core4 FIFO51 with radarcan below the unchanged
  controlsd/selfdrived FIFO53. This supersedes the card/planner placements in
  earlier entries. Camera/UI remain SCHED_OTHER; model/DM stay on core7.
  The selected 60-second trial reduced road/wide maximum ages to 36.889/37.335ms
  but increased planner maximum work from about 8ms to 19ms and radar input
  maximum age from about 15ms to 25ms. No CAN/pose/model-gap failure occurred.
  DM was disabled; loaded driving, DM-enabled behavior and C3 are unvalidated.
  Core6 is reserved by application placement, not free of all kernel/IRQ work.
  Preserve pose limits and radar semantics. See docs/camera_core5_trial.md.

- On 2026-09-22, parked Ioniq 5 C4 follow-up reproduced a 91.961ms road-camera
  delay, model input frame gap and invalid odometry/pose inputs with ftrace off;
  IMU ages stayed below 34ms. Live boot args isolate only cores6..7. Kernel
  tracing on core5 verified ready-camera scheduling delays behind normal
  proclogd/kswapd work and FIFO planner/radard. The high-reclaim trace also had
  diagnostic tmpfs overhead; do not treat its frequency as an unperturbed result.
  The camera/IRQ core5 trial below is rolled back to core6, retaining UI on
  cores0..3 and camera/UI SCHED_OTHER. A short 5/6/5 parked comparison reduced
  core6's observed tail/runqueue wait but added about 3ms mean camera age.
  A nice=-10 trial did not materially improve mean/p99; keep nice0. Preserve
  other process placements and pose limits. This is a measured mitigation, not
  proof of a driving fix, C3 benefit or the cause of earlier SOF/IFE faults.
  See docs/camera_core5_trial.md for evidence and limitations.

- On 2026-09-22, PV5 follow-up `0000022a--99e06b0cc0--17` disproved
  interpreting A-CAN 0x380 bit 6 falling as camera passage: roughly 4.7 s
  notification pulses ended while MapSource=2 and a 30 km/h camera still
  had 139 m of tracked distance. Do not use that edge or byte value 0x04 as
  proof of passage. Retain a matched PV5 camera only while fresh messages
  confirm the same MapSource=2 enforcement limit. End/change/invalidity or
  more than one second of message loss clears current and queued cameras;
  cached profiles cannot reinsert them. Queued previews alone never authorize
  PV5 camera control. Consume a completed camera's unchanged map warning;
  a new warning without a new matched profile uses a separate virtual distance.
  PV5 does not decode current-route/position 0x4B9/0x4B4: do not claim that
  generic route-reset code detects its departure. If stock enforcement remains
  unchanged after a turn, this cancellation cannot detect that turn independently.
  Follow-up replay reconstructs initial targets from logged distances because
  the preceding segment is unavailable; current cancellation drops those old
  previews and uses the warning's virtual distance at the reported pulse end.
  Cancellation/recovery/completion tests are synthetic, not vehicle validation.
  Earlier bit-transition tests did not establish physical passage semantics.

- On 2026-09-21, after Ioniq 5 C4 `00000f90--96d7dcd525--4` reproduced a
  101 ms wide-camera SOF gap, the user authorized a CPU-placement trial:
  main UI uses cores0..3 with SCHED_OTHER (core0 bootstrap), camerad and its
  camera IRQ targets move from core6 to core5. card remains core6 FIFO53;
  planner/radard remain core5 FIFO51 and camera keeps normal scheduling.
  Preserve the UI's verified SCHED_OTHER contract and pose validity limits.
  This supersedes the camera/UI placements described in older observations,
  not radar isolation or cluster affinity. No C3/C4 vehicle benefit is yet
  validated; do not claim same-core contention caused the camera fault.
  See docs/camera_core5_trial.md for scope, trade-offs and validation.

- On 2026-09-21, ID.4 replay showed that adding CP.radarDelay (0.8 s) to
  distance alignment could switch the selected lead to a farther CAN object.
  The user approved zero extra distance projection for VW MEB. Use the shared
  radar_motion/timing.py policy in runtime and NAS replay; preserve measured
  camera/publication skew. Do not also zero CP.radarDelay: its ego-history
  compensation and velocity/acceleration effects have not been recalibrated.
  Other platforms retain their existing delay. See
  docs/meb_radar_distance_alignment.md for scope and regression evidence.

- On 2026-09-21, K9 C4 logs reproduced locationd timing-check invalidity from
  repeated IMU timestamps over 100 ms old. Historical captures first showed
  these failures after the September 19 update, despite unchanged HUD 10 FPS,
  cores 1..4 and FIFO 10. The user authorized normal SCHED_OTHER scheduling for
  cluster autorun/render workers so sensord FIFO 1 and other realtime work
  take precedence. Keep legacy ClusterHudPriority/environment overrides from
  restoring FIFO; retain FPS and core selection. This is a contention mitigation,
  not a proved fix for the OS/runtime regression. Do not weaken pose validity
  thresholds or claim vehicle validation from desktop tests. Official 521db4c
  changes initial gyro-bias covariance, not the observed sensor timestamp delays.

- On 2026-09-21 the user authorized radar optimization and preprocessing
  isolation to reduce card/camerad contention on core6, with mandatory radar
  regression validation. RadarInterface/liveTracks now belong to radarcan on
  core4 FIFO51 (below controlsd/selfdrived FIFO53); card remains core6 FIFO53,
  model-driven radard/planner core5. Preserve carState.radarInput batch metadata
  and non-conflated CAN/ego joining: using an arbitrary latest ego sample breaks
  delay/filter cadence. Keep planner's existing fast liveTracks path during this
  first isolation step. See docs/radar_process_isolation.md for equivalence,
  corpus failures and limits. C3/C4 device timing/camera improvements are NOT
  yet validated. Never present same-core contention as a proved IFE root cause
  or desktop speedup as a vehicle result. Radar changes also require NAS replay
  deployment and actual result verification below.

- On 2026-09-20, EV9 `3eef70e8fb92485c` (tizi/C3 family) reproduced Cinque v3
  dropped-frame odometry invalidity even with `xiaoge_data` stopped. Raw-image
  upload averaged 24.75 ms and model execution 50.69 ms; C4 `07b62e389ed26c81`
  used the same artifact at 13.94 ms upload / 39.73 ms execution. Old TG code
  warped on QCOM before transferring model-sized images, whereas generic v3
  uploads full NV12 images before AMD warp. The user approved C3-only QCOM
  pre-upload warp while retaining the existing C4 path. See
  `docs/c3_preupload_warp.md` for implementation, validation limits and evidence.
  EV9 segment `000002c9--15d447d91b--0` on 9a349b60 failed the QCOM/AMD pixel
  comparison and fell back to AMD (7,471,616 USB bytes, about 24.8 ms upload).
  At that stage the optimization was NOT confirmed active. Diagnose the
  per-probe mismatch details before changing warp math or acceptance criteria.
  Follow-up `000002ca--50469cb155--0` on 820f82ea found 16 repeat-stable
  projective-only mismatches; all eight logged samples reconstruct as adjacent
  source pixels at half-pixel rounding boundaries. Validation now checks each
  mismatch against correct-camera/plane NV12 source values within 0.00025
  source pixels of a rounding boundary. Do not replace this with a percentage
  or intensity tolerance. On 2026-09-21, EV9 `000002cc--03d0a44f7d--10`
  on 2723a8eb confirmed QCOM active: 393,728 USB bytes, 5.36 ms upload,
  34.98 ms mean model execution. Four remaining warnings matched complete
  camera streams with 12.6-13.2 ms SOF skew: Carrot's strict 10 ms pairing
  discarded four main frames. Current pairing allows at most 20 ms skew;
  metadata replay retains all 1,200 EV9 pairs while preserving real Ioniq
  phase-slip/IFE-loss gaps. This is not on-device validation of the pairing fix.
  Official v3 also publishes invalid odometry after a real main-frame gap;
  do not describe this policy as a Carrot-only regression. Official pairing
  logs >10 ms skew but proceeds; Carrot still bounds large/stale pairs.
  Preserve official model input/outputs and recurrent state; never hide overload
  by weakening pose validity. Evaluate model/runtime updates per device family;
  do not assume C4 validation covers C3, or automatically freeze all C3 models.
  Keep World Model experiments local and apply its separate validation rules.

- As of 2026-09-20, the user requested deletion of the remote `carrot-worldmodel`
  branch to prevent others from installing an unfinished experiment. Keep this
  experiment local only; do not recreate or push its remote branch unless the
  user explicitly authorizes publication again. Continue applying common
  `carrot-wip` changes locally while preserving World Model-specific artifacts
  and runtime work. Only `carrot-wip` must be pushed for shared changes; this
  exception does not restore any retired branch. World Model has passed isolated
  synthetic inference, but vehicle control integration remains unvalidated.

- As of 2026-09-19, the user requests full integration of `carrot-cinque_v3` into
  `carrot-wip`, including the pinned Cinque v3 eGPU model/runtime, AGNOS
  `19.8-carrot-bt1`, and Bluetooth remote features. This supersedes the earlier
  Cinque v2/OS separation below. Keep the internal-GPU driving model unchanged;
  driver monitoring uses official Super Leicht (#38942). After successful
  integration the user explicitly retired `carrot-cinque_v3`; `carrot-wip` is
  the sole maintained top-level `carrot-*` branch. Do not recreate v3 or push
  changes to its detached worktree. Its complete history is merged into wip.

- Whenever radar detection or lead-selection code changes, update the NAS Carrot Routes
  radar replay service in the same task. The `Carrot Routes image` GitHub workflow builds
  committed shared code using `tools/carrot_route_vault/build_bundle.py`; the NAS scheduled
  updater pulls, validates and deploys the tested image to the existing
  `/volume1/docker/carrot-route-vault` project. Use this automatic path for routine updates;
  do not manually copy sources or rebuild on the NAS. Verify the workflow and NAS updater
  report the intended commit, and verify an actual upload-result page and
  its recalculated radar data before reporting completion. This includes replay adapters and
  shared detection dependencies such as `radar_motion`, `cluster`, cut-in helpers, and required
  cereal/DBC compatibility changes. Keep the server's code fingerprint/cache invalidation and
  deployed `SOURCE_COMMIT` current; a vehicle-branch push alone does not complete this work.
- For long-running work, treat user questions, status checks, clarifications, and added in-scope
  requests as interruptions to answer while continuing the active work. Stop an active process or
  abandon the task only when the user explicitly asks to stop, cancel, pause, or replace it.
- Apply model selection/artifacts, model and branch names, required model compatibility changes,
  and branch-specific features (such as YOLO2) only to their relevant branches. Preserve these
  differences when synchronizing shared code; do not spread an experiment to other branches.
  The user will explicitly identify new feature experiments and their target branches.
- As of 2026-09-13, `carrot-wip` is the sole maintained top-level `carrot-*` branch.
  It incorporates the complete `carrot-cinque_v2` history. Its former Cinque v2
  selection was superseded by the 2026-09-19 integration above.
  Commit and push common changes, including radar processing and Carrot Web, to `carrot-wip`;
  verify it matches `origin/carrot-wip` with no unpushed commits before completion.
  Do not recreate retired branches or synchronize changes to their archive tags or detached
  worktrees. Retired local branch tips are preserved under `archive/2026-09-13/<branch>`.
  Namespaced contributor branches such as `thftgr/carrot-*` are outside this consolidation.
- Create new model or feature experiment branches from current `carrot-wip` only when the user
  explicitly requests them. Keep their model selections, generated display assets, compatibility
  changes and dedicated features scoped to those experiments; agree their maintenance scope
  with the user instead of automatically restoring the retired multi-branch synchronization rule.
- The 2026-09-17 exception maintaining `carrot-cinque_v3` separately ended on
  2026-09-19 after its complete integration and the user's explicit deletion request.
- On this Windows workstation, vehicle tmux session captures are stored under
  `\\DS1821P\openpilot\<branch>`. When tmux is mentioned, search the directory for the known
  branch for a vehicle folder whose name ends with the exact dongle ID. If the branch is unknown,
  search `\\DS1821P\openpilot` across branch directories for the exact dongle ID first. Do not
  start by looking for a local Windows or WSL tmux installation.
- Big-model ONNX files and manifests are hosted on the user's NAS under
  `\\DS1821P\openpilot\models\<model-directory>`. Vehicles download the same files through
  `https://upload.shind0.synology.me/models/<model-directory>/`. For a new big-model branch,
  create a distinct model directory, place the verified ONNX and `manifest.json` there, and point
  the branch at that NAS manifest. Do not use GitHub LFS as the vehicle download source.
- Navigation deceleration behavior for the `origin/thftgr/navi-stream` branch is documented in
  `docs/carrot_navi_7713_7714_deceleration.md`.
- The 7714-only control comparison between `origin/carrot-wip` and `origin/thftgr/navi-stream` is
  documented in `docs/carrot_navi_7714_branch_comparison.md`.
- When changing the UDP 7713 legacy navigation path, TCP 7714 Carrot Navi v2 path, shared
  `CarrotServ` speed selection, or the on-road/cluster speed-source UI, update that document and
  the focused tests together.
- Both `origin/carrot-wip` and `origin/thftgr/navi-stream` evaluate a new 7714 speed item before
  assigning the current `lane_current.road_category`. A present lane item without that key becomes
  category 0. This can suppress primary SDI type 22 (`xSpdType=-1`) even though raw 7714 UI shows it;
  7713 assigns `roadcate` before `_update_sdi()` and does not have this ordering failure.
- The `origin/thftgr/navi-stream` cluster road-camera/map flicker analysis is documented in
  `docs/cluster_road_camera_map_flicker_analysis.md`. The hardware H.264 map and TICI road camera
  both use `samplerExternalOES` on texture unit 0; each external image must be rebound immediately
  before every draw, not only when its source frame changes.

# Vehicle settings snapshots

- On this Windows workstation, uploaded vehicle settings are stored under
  `W:\<branch>\<car-fingerprint> <dongle-id>\toggles-YYYYMMDD-HHMMSS.json`.
- To find a vehicle's most recent settings, first search all of `W:\` for directories whose names
  end with the exact dongle ID. Gather `toggles-*.json` from every matching directory and select the
  file with the newest timestamp encoded in its filename.
- A dongle can appear under several branch or fingerprint directories. For incident analysis,
  narrow the matches using the branch and car fingerprint from the route/upload metadata, then
  inspect the newest snapshot at or before the incident time and compare it with the newest later
  snapshot.
- Treat the JSON values as raw Params values; for example, `StoppingAccel` is stored in hundredths
  of m/s^2.

# Vehicle route log lookup

- On this Windows workstation, vehicle route logs are stored under `\\DS1821P\openpilot\routes`. Whenever
  the user mentions an `rlog`, a route log, or a vehicle log, start by searching that share for a
  vehicle directory whose name ends with the exact dongle ID or device ID. The vehicle directory
  name identifies the car fingerprint; its child directories identify the route/segment numbers.
  Do not start by searching the repository, tmux captures, or another route root.

- A `Carrot Dashcam Upload` result is always uploaded under `\\DS1821P\openpilot\routes`. When the user
  provides a `Carrot Dashcam Upload` block, resolve that local route first and do not start from
  the remote result link, the repository, tmux captures, or another route root. Build the exact
  preferred log path as
  `\\DS1821P\openpilot\routes\<Car name> <DongleId>\<Result segment>\rlog.zst`.
- Decode presentation escaping before building the path: Markdown `\_` is `_`, URL `%20` is a
  space, and the result link's final directory name is the route segment.
- If the exact path is absent, search `\\DS1821P\openpilot\routes` for a vehicle directory ending
  in the exact dongle ID and then the exact result segment. Prefer `rlog.zst`; use `qlog.zst` only
  when the full log is unavailable.
- Treat Upload Time, Branch, and Commit as incident-analysis metadata, not as path components.

# Vehicle rlog decoding

- For full rlog analysis, use the full OpenPilot cereal schema. Prefer
  `openpilot.tools.lib.logreader.LogReader`; do not use
  `opendbc.car.logreader.LogReader(..., only_union_types=True)` to determine which services are
  present. The opendbc reader loads the reduced `opendbc/car/rlog.capnp` schema and silently drops
  services unknown to it, which can make `carState`, `carrotMan`, `navInstruction`,
  `navInstructionCarrot`, `controlsState`, and `carControl` appear absent.
- On Windows, if importing `openpilot.tools.lib.logreader` fails because of platform-only
  dependencies such as `fcntl`, decompress the `.zst` file with `zstandard` and parse it directly
  with `openpilot.cereal.log.Event.read_multiple_bytes`. Use `opendbc.car.logreader` only for an
  intentionally CAN-only inspection.
- Before reporting that a service is missing, count message types with the full cereal schema and
  inspect at least one expected service value. When calculating segment-relative time, use the
  first message of the analyzed service (for example `can` or `carState`) rather than `initData`,
  whose boot-time timestamp can make later segments appear cumulatively longer.

# Carrot Web setting descriptions

- Apply these rules to every new or edited setting, including detail rows, device
  settings and Web settings. Update Korean, English and Simplified Chinese together.
  Keep the meaning, option numbers, units, limitations and warnings consistent.
- Start with what changes. Use short lines and one value per line for modes
  (for example, `0: 사용 안 함`, `0: Off`, `0: 关闭`). Use compact Korean endings
  such as 함, 됨, 끔 and 필요. Use short, natural English and Chinese equivalents.
- Keep essential safety limits, prerequisites and restart requirements visible.
  Omit implementation history, protocol details, repeated ranges and explanations
  of other controls. Keep additional technical detail in the expandable guide.
- Link directly related controls instead of repeating their instructions. In
  `openpilot/selfdrive/carrot_settings.json`, list their exact parameter names in
  `related` on the source item. Use the filtered catalog and localized titles,
  skip unavailable controls, and open a child through its parent detail screen.
  A link must only navigate, never change a value.
- Check all three descriptions and link targets in the settings schema tests.
  Verify navigation for changed links in Carrot Web, including narrow screens.

# User documentation policy

- Do not create or edit files under `docs/user/ko/` or `docs/user/en/` unless the user explicitly
  requests user-documentation work. User-visible code changes alone do not authorize guide edits.
- The user has explicitly requested that every user-visible setting addition, removal, or behavior
  change update the relevant Korean and English user guides in the same change. Treat setting work
  as user-documentation work, keep the catalog summary and detailed guide synchronized with the
  implementation, and run the user-docs validator.
- Also keep setting-level explanations in the generated GitHub Wiki workflow. Keep explanations
  specific to web-only features in the localized UI instead of duplicating web internals into
  `docs/user/`.
- `docs/user/docs_map.json` and `tools/docs/check_user_docs.py` are validation aids, not instructions
  to generate documentation. For an ordinary code pull request without explicitly requested docs,
  record a concrete `Docs-Not-Needed: <reason>` in the PR body when the workflow requires it.
  For direct pushes, put the reason in each affected commit message; it only exempts that
  commit. Settings-related rules remain required; other mapped changes produce review advice
  and do not authorize unsolicited guide edits. Settings behavior changes still require the
  relevant Korean/English guides and Wiki explanations, even when outside mapped paths.
- Do not place private, internal-only, credential-bearing, or non-public feature documentation in
  `docs/user/` or link it from the public Wiki.

# Settings Wiki authoring

- On 2026-10-08, the user explicitly gave standing approval to commit and push
  task-related Wiki updates to `https://github.com/ajouatom/openpilot.wiki.git`,
  including its default `master` branch. Do not ask for separate Wiki-push
  confirmation again for requested work. Continue following the authoring and
  validation rules below and preserve unrelated Wiki content.

- Before editing generated settings Wiki content or its generator, read
  `tools/docs/wiki_settings/AUTHORING_GUIDE.md` completely.
- In an existing generated Wiki setting page, edit only the matching `CARROT:MANUAL` region.
  Preserve every `CARROT:*` marker and never hand-edit `CARROT:AUTO` content.
- Verify behavior against the current `carrot-wip` implementation instead of inferring it from the
  parameter name. Run the Wiki validator and focused generator tests after editing.
- Generated setting pages carry the same authoring-guide URL in a hidden `CARROT:AUTHORING` marker
  so an agent working from the Wiki checkout alone can discover the canonical rules.
