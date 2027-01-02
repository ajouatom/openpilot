using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0x8e2af1e708af8b8d;

# ******* events causing controls state machine transition *******

# IMPORTANT: This struct is to not be modified so old logs can be parsed
struct OnroadEventDEPRECATED @0x9b1657f34caf3ad3 {
  name @0 :EventName;

  # event types
  enable @1 :Bool;
  noEntry @2 :Bool;
  warning @3 :Bool;   # alerts presented only when  enabled or soft disabling
  userDisable @4 :Bool;
  softDisable @5 :Bool;
  immediateDisable @6 :Bool;
  preEnable @7 :Bool;
  permanent @8 :Bool; # alerts presented regardless of openpilot state
  overrideLateral @10 :Bool;
  overrideLongitudinal @9 :Bool;

  enum EventName @0xbaa8c5d505f727de {
    canError @0;
    steerUnavailable @1;
    wrongGear @4;
    doorOpen @5;
    seatbeltNotLatched @6;
    espDisabled @7;
    wrongCarMode @8;
    steerTempUnavailable @9;
    reverseGear @10;
    buttonCancel @11;
    buttonEnable @12;
    pedalPressed @13;  # exits active state
    preEnableStandstill @73;  # added during pre-enable state with brake
    gasPressedOverride @108;  # added when user is pressing gas with no disengage on gas
    steerOverride @114;
    cruiseDisabled @14;
    speedTooLow @17;
    outOfSpace @18;
    overheat @19;
    calibrationIncomplete @20;
    calibrationInvalid @21;
    calibrationRecalibrating @117;
    controlsMismatch @22;
    pcmEnable @23;
    pcmDisable @24;
    radarFault @26;
    brakeHold @28;
    parkBrake @29;
    manualRestart @30;
    joystickDebug @34;
    longitudinalManeuver @124;
    steerTempUnavailableSilent @35;
    resumeRequired @36;
    preDriverDistracted @37;
    promptDriverDistracted @38;
    driverDistracted @39;
    preDriverUnresponsive @43;
    promptDriverUnresponsive @44;
    driverUnresponsive @45;
    belowSteerSpeed @46;
    lowBattery @48;
    accFaulted @51;
    sensorDataInvalid @52;
    commIssue @53;
    commIssueAvgFreq @109;
    tooDistracted @54;
    posenetInvalid @55;
    preLaneChangeLeft @57;
    preLaneChangeRight @58;
    laneChange @59;
    lowMemory @63;
    stockAeb @64;
    ldw @65;
    carUnrecognized @66;
    invalidLkasSetting @69;
    speedTooHigh @70;
    laneChangeBlocked @71;
    relayMalfunction @72;
    stockFcw @74;
    startup @75;
    startupNoCar @76;
    startupNoControl @77;
    startupNoSecOcKey @125;
    startupMaster @78;
    fcw @79;
    steerSaturated @80;
    belowEngageSpeed @84;
    noGps @85;
    wrongCruiseMode @87;
    modeldLagging @89;
    deviceFalling @90;
    fanMalfunction @91;
    cameraMalfunction @92;
    cameraFrameRate @110;
    processNotRunning @95;
    dashcamMode @96;
    selfdriveInitializing @98;
    usbError @99;
    cruiseMismatch @106;
    canBusMissing @111;
    selfdrivedLagging @112;
    resumeBlocked @113;
    steerTimeLimit @115;
    vehicleSensorsInvalid @116;
    locationdTemporaryError @103;
    locationdPermanentError @118;
    paramsdTemporaryError @50;
    paramsdPermanentError @119;
    actuatorsApiUnavailable @120;
    espActive @121;
    personalityChanged @122;
    aeb @123;

    radarCanErrorDEPRECATED @15;
    communityFeatureDisallowedDEPRECATED @62;
    radarCommIssueDEPRECATED @67;
    driverMonitorLowAccDEPRECATED @68;
    gasUnavailableDEPRECATED @3;
    dataNeededDEPRECATED @16;
    modelCommIssueDEPRECATED @27;
    ipasOverrideDEPRECATED @33;
    geofenceDEPRECATED @40;
    driverMonitorOnDEPRECATED @41;
    driverMonitorOffDEPRECATED @42;
    calibrationProgressDEPRECATED @47;
    invalidGiraffeHondaDEPRECATED @49;
    invalidGiraffeToyotaDEPRECATED @60;
    internetConnectivityNeededDEPRECATED @61;
    whitePandaUnsupportedDEPRECATED @81;
    commIssueWarningDEPRECATED @83;
    focusRecoverActiveDEPRECATED @86;
    neosUpdateRequiredDEPRECATED @88;
    modelLagWarningDEPRECATED @93;
    startupOneplusDEPRECATED @82;
    startupFuzzyFingerprintDEPRECATED @97;
    noTargetDEPRECATED @25;
    brakeUnavailableDEPRECATED @2;
    plannerErrorDEPRECATED @32;
    gpsMalfunctionDEPRECATED @94;
    roadCameraErrorDEPRECATED @100;
    driverCameraErrorDEPRECATED @101;
    wideRoadCameraErrorDEPRECATED @102;
    highCpuUsageDEPRECATED @105;
    startupNoFwDEPRECATED @104;
    lowSpeedLockoutDEPRECATED @31;
    lkasDisabledDEPRECATED @107;
    soundsUnavailableDEPRECATED @56;
  }
}

# ******* main car state @ 100hz *******
# all speeds in m/s

struct CarState {
  # CAN health
  canValid @26 :Bool;       # invalid counter/checksums
  canTimeout @40 :Bool;     # CAN bus dropped out
  canErrorCounter @48 :UInt32;

  # car speed
  vEgo @1 :Float32;            # best estimate of speed
  aEgo @16 :Float32;           # best estimate of aCAN cceleration
  vEgoRaw @17 :Float32;        # unfiltered speed from wheel speed sensors
  vEgoCluster @44 :Float32;    # best estimate of speed shown on car's instrument cluster, used for UI

  vCruise @53 :Float32;        # actual set speed
  vCruiseCluster @54 :Float32; # set speed to display in the UI

  yawRate @22 :Float32;     # best estimate of yaw rate
  standstill @18 :Bool;
  wheelSpeeds @2 :WheelSpeeds;

  # gas pedal, 0.0-1.0
  gas @3 :Float32;        # this is user pedal only
  gasPressed @4 :Bool;    # this is user pedal only

  engineRpm @46 :Float32;

  # brake pedal, 0.0-1.0
  brake @5 :Float32;      # this is user pedal only
  brakePressed @6 :Bool;  # this is user pedal only
  regenBraking @45 :Bool; # this is user pedal only
  parkingBrake @39 :Bool;
  brakeHoldActive @38 :Bool;

  # steering wheel
  steeringAngleDeg @7 :Float32;
  steeringAngleOffsetDeg @37 :Float32; # Offset betweens sensors in case there multiple
  steeringRateDeg @15 :Float32;
  steeringTorque @8 :Float32;      # TODO: standardize units
  steeringTorqueEps @27 :Float32;  # TODO: standardize units
  steeringPressed @9 :Bool;        # if the user is using the steering wheel
  steerFaultTemporary @35 :Bool;   # temporary EPS fault
  steerFaultPermanent @36 :Bool;   # permanent EPS fault
  invalidLkasSetting @55 :Bool;    # stock LKAS is incorrectly configured (i.e. on or off)
  stockAeb @30 :Bool;
  stockFcw @31 :Bool;
  espDisabled @32 :Bool;
  accFaulted @42 :Bool;
  carFaultedNonCritical @47 :Bool;  # some ECU is faulted, but car remains controllable
  espActive @51 :Bool;
  vehicleSensorsInvalid @52 :Bool;  # invalid steering angle readings, etc.
  lowSpeedAlert @56 :Bool;  # lost steering control due to a dynamic min steering speed

  # cruise state
  cruiseState @10 :CruiseState;

  # gear
  gearShifter @14 :GearShifter;

  # button presses
  buttonEvents @11 :List(ButtonEvent);
  buttonEnable @57 :Bool;  # user is requesting enable, usually one frame. set if pcmCruise=False
  leftBlinker @20 :Bool;
  rightBlinker @21 :Bool;
  genericToggle @23 :Bool;

  # lock info
  doorOpen @24 :Bool;
  seatbeltUnlatched @25 :Bool;

  # clutch (manual transmission only)
  clutchPressed @28 :Bool;

  # blindspot sensors
  leftBlindspot @33 :Bool; # Is there something blocking the left lane change
  rightBlindspot @34 :Bool; # Is there something blocking the right lane change
  leftBlindspotOem @95 :Bool; # vehicle BSD-only left source before ONNX merge
  rightBlindspotOem @96 :Bool; # vehicle BSD-only right source before ONNX merge
  leftBlindspotOnnx @97 :Bool; # ONNX BSD-only left source
  rightBlindspotOnnx @98 :Bool; # ONNX BSD-only right source
  blindspotSplitSourcesValid @99 :Bool; # split blindspot source fields are valid and should be trusted

  fuelGauge @41 :Float32; # battery or fuel tank level from 0.0 to 1.0
  charging @43 :Bool;

  # process meta
  cumLagMs @50 :Float32;

  vCluRatio @58 :Float32;
  logCarrot @59 :Text;
  softHoldActive @60 :Int16;    #0: not active, 1: active ready, 2: activated
  activateCruise @61 :Int16;
  latEnabled @62 :Bool;
  pcmCruiseGap @63 :Int16;      #0: can't read, 1,2,3,4: gap setting
  speedLimit @64 :Float32;
  speedLimitDistance @65 :Float32;
  gearStep @66 :Int16;          
  tpms @67 : Tpms;
  useLaneLineSpeed @68 : Float32;
  leftLatDist @69 : Float32;  # distance to left lane line
  rightLatDist @70 : Float32; # distance to right lane line
  leftLongDist @71 : Float32; # distance to left lane line in the direction of travel
  rightLongDist @72 : Float32; # distance to right lane line in the direction of travel
  carrotCruise @73 : Int16;
  leftLaneLine @74 : Int16; # -1: no lane, 0: dashed, 1: solid, +10: white, +20: yellow, +30: blue, ex) 21: solid yellow
  rightLaneLine @75 : Int16; # -1: no lane, 0: dashed, 1: solid, +10: white, +20: yellow, +30: blue, ex) 21: solid yellow
  datetime @76 :UInt64; # timestamp in milliseconds since epoch
  leftRearLongDist @77 :Float32; # rear-left corner radar longitudinal distance
  rightRearLongDist @78 :Float32; # rear-right corner radar longitudinal distance
  leftRearLatDist @79 :Float32; # rear-left corner radar lateral distance
  rightRearLatDist @80 :Float32; # rear-right corner radar lateral distance
  trailerConnected @81 :Bool; # trailer connection state after disconnect debounce
  ureaGauge @82 :Float32; # diesel exhaust fluid/urea tank level from 0.0 to 1.0
  cruiseSpeedBigStep @83 :Bool; # VW: cruise +/- button is a stage-2 (swipe/long) press -> use big increment
  steeringCurvature @84 :Float32; # VW MEB: measured road curvature from EPS (QFK_01), rad/m. Used for closed-loop curvature correction.
  evModeActive @85 :Bool; # decoded hybrid power-flow mode calls for the EV indicator
  evModeValid @86 :Bool; # evModeActive is backed by a fresh, checksum-valid CAN frame of the expected bus and length
  speedBumpDistance @87 :Float32; # distance to a speed bump received from the stock navigation CAN, meters
  schoolZoneActive @88 :Bool; # stock-navigation kind 7 currently indicates a 30 km/h speed-limit zone
  vehicleNaviActive @89 :Bool; # a valid stock-navigation CAN profile is currently relevant
  vehicleNaviSectionActive @90 :Bool; # stock-navigation kind 7 indicates a non-school speed-limit section
  vehicleNaviSpeed @91 :Float32; # raw speed from the active stock-navigation CAN profile, kph
  vehicleNaviAvailable @92 :Bool; # stock-navigation 0x4BE has been observed during this drive
  radarInput @93 :RadarInput;
  steeringTouch @94 :SteeringTouch;
  leftBlinkerStalkCount @100 :UInt8;  # +1 (wrapping) on every left turn-signal lever press; the lamp-based leftBlinker cannot show a press while the lamp is already flashing
  rightBlinkerStalkCount @101 :UInt8; # +1 (wrapping) on every right turn-signal lever press
  blinkerLever @102 :UInt8;           # turn-signal lever position: 0 released, 1 one-touch (half) detent, 2 latched
  blinkerLamp @103 :UInt8;            # turn-signal lamp right now (no hold): 0 dark, 1 left lit, 2 right lit

  vehicleGps @104 :VehicleGps;
  autoTurnSignalDirection @105 :UInt8; # automatic ownership, including an unconfirmed cancellation tail
  autoTurnSignalStatus @106 :Text;
  turnSignalDriverValid @107 :Bool;
  turnSignalDriverDirection @108 :UInt8; # actual stalk: 0 released, 1 left, 2 right
  autoTurnSignalReadyRequestId @109 :UInt64; # TX echoed and lamps confirmed for this automatic maneuver; zero otherwise
  tbtRearInputsAvailable @110 :Bool; # fresh CANFD OEM BSD input for the TBT physical-indicator trigger only (BSD-only since 2026-10-30)
  tbtRightRearBlocked @111 :Bool = true; # OEM right BSD warning or invalid/stale BSD; no corner-distance veto; manual admission unchanged
  laneLineInfoMonoTime @112 :UInt64; # exact OEM lane type/colour CAN observation; zero means unknown, manual indicator only
  teslaTrafficControl @113 :TeslaTrafficControl;
  stockSccFault @114 :Bool; # Casper SCC12 controller fault (older logs used raw FCA11 here)
  cruiseCancelState @115 :Bool; # Carrot cruise CANCEL latch, cleared by SET/RES or +/-.
  # joongyu01: was @113..@117 before carrot-wip took @113 (2026-11-08), @114 (2026-11-09) and @115 (2026-11-10); logs from older merges decode these shifted; paddlePause was @120 (2026-11-16..merge), @133 (2026-12-07..merge), @141 (2026-12-08..12-09 merge), @142 (2026-12-09..12-16 merge); clusterSpeedLimit was @143 (2026-12-14..12-16 merge), @149 (2026-12-16..12-21 merge); paddlePause was @148 (2026-12-16..12-21 merge); autoBlinkerPaused/driverRecordingPaused were @150/@151 (2026-12-19..12-21 merge). Rust kept those until 2026-12-22, with standstillGasTapTime @152 and vehicleNaviLinkClass/LinkSpeed/TemporaryTarget @153..@155
  naviTunnel @116 :Bool; # 0x4A3 TunnelExist in a tunnel the stock navigation announced as no-lane-change (0x162 SIGNS 16; TunnelLaneChangeHold)
  naviRoundabout @117 :Bool; # stock cluster 0x162 SIGNS=24 rose in the last 20 s and below 60 km/h (RoundaboutLaneChangeHold): no Kick or auto lane change
  paddleStopActive @118 :Bool; # joongyu01: card still owns a paddle stop (slowing or handed to a light); the + paddle clears it
  naviMotorway @119 :Bool; # joongyu01: fresh stock HDA 0x4A3 LinkClass 1 (motorway); road-class fallback when carrotNavi cannot say
  vehicleNaviCurveDistance @120 :Float32; # distance to controlling stock-navi 0x094/0x4BA/0x4B7/0x098/0x4B0 curvature spot, m
  vehicleNaviCurveSpeed @121 :Float32; # 100% reference speed from radius-decoded curvature, kph
  vehicleNaviCurveCurvature @122 :Float32; # decoded signed curvature (+left / -right), 1/m
  vehicleNaviCurveRouteActive @123 :Bool; # 0x099/0x4B9/0x4B5 CalculatedRoute == 1
  vehicleNaviCurveRouteState @124 :UInt8; # 0 MPP, 1 calculated route, 2 recalculating, 3 invalid
  vehicleNaviCurveTargetSpeed @125 :Float32; # factor-adjusted apex target speed, kph
  vehicleNaviCurveIsRamp @126 :Bool; # true when controlling spot comes from 0x098/0x4B0 branch ramp profile
  vehicleNaviCurveRoadAllowed @127 :Bool; # true when fresh 0x364/0x4A3 LinkClass is 1 (freeway) or 2 (IC/JC ramp)
  vehicleNaviJunctionType @128 :UInt8; # 0 none, 1 diverge/exit fork, 2 merge/on-ramp
  vehicleNaviJunctionSide @129 :UInt8; # 0 unknown, 1 left, 2 right
  vehicleNaviJunctionDistance @130 :Float32; # meters to upcoming junction/taper (0 while inside active taper)
  vehicleNaviJunctionLane @131 :UInt8; # 1-indexed lane number from 0x094/0x4B7 ptype=16 v1>>1 (0 unknown)
  vehicleNaviFrwInfo @132 :UInt8; # fresh 0x364/0x4A3 Frwinfo (0 none, 1..4 fork within ~500 m)
  vehicleNaviTurnInfo @133 :Int8; # stock guidance: -1 inactive, 1..8 Carrot xTurnInfo, 9 straight, 10 roundabout guidance
  vehicleNaviTurnDistance @134 :Float32; # dead-reckoned stock turn distance, m; ADASIS may hold through -35m
  vehicleNaviTurnNextDistance @135 :Float32; # distance to 2nd upcoming stock-navi 0x2A3 turn point, m
  vehicleNaviTurnDisplayType @136 :UInt8; # raw 0x2A3 TBT_DISPLAY_TYPE byte 8 (0 when inactive)
  vehicleNaviControlledAccessRoad @137 :Bool;
  vehicleNaviCurrentLane @138 :UInt8; # EV4 camera estimate, counted from the left; 0 unknown
  vehicleNaviLaneCount @139 :UInt8; # estimated number of lanes; 0 unknown
  vehicleNaviExitPoints @140 :List(VehicleNaviExitPoint); # raw stock-navi exit stubs (branch points) and exit tapers ahead
  vehicleNaviTurnSource @141 :UInt8; # 0 unavailable/older producer, 1 explicit TBT, 2 ADASIS receiver (including inactive)
  stockSccNoLeadRecovery @142 :Bool; # legacy Casper no-target recovery, retained for older logs
  stockSccNoLeadInterruption @143 :Bool; # legacy Casper no-target interruption
  stockFcaFault @144 :Bool; # original FCA11 status / failure, before TX processing
  stockFcaFaultConfirmed @145 :Bool; # persistent FCA failure or explicit AEB failure
  stockSccLeadUnavailable @146 :Bool; # sustained or repeated loss of SCC11 data
  stockSccLeadFrozen @147 :Bool; # fresh SCC11 frames with implausibly frozen object data
  stockSccLeadInvalid @148 :Bool; # raw SCC11 interruption; blocks recovery only, never trips a fault alone
  parallaxAutoState @149 :UInt8; # 0 idle, 1 section, 2 off, 3 crossing, 4 curve, 5 stopped lead, 6 ready. Does not engage cruise.
  paddlePause @150 :Bool; # joongyu01: Hyundai CAN-FD camera SCC is sent ACCMode 0 under a held paddle (+0.3 s bridge), while moving; controlsd runs LoC off (planner resets)
  clusterSpeedLimit @151 :Float32; # CCNC 0x162 road-limit sign, kph. 0 blank, stale or unknown. Independent of speedLimit.
  autoBlinkerPaused @152 :Bool; # Automatic lamps only. Cruise cancellation remains independent.
  driverRecordingPaused @153 :Bool; # Session only, independent of driver monitoring.
  # Rust only from here. New Python fields go before these, which then move up.
  standstillGasTapTime @154 :Float64; # release of a short accelerator tap begun at standstill while engaged, monotonic seconds; 0 if absent

  vehicleNaviLinkClass @155 :UInt8 = 255; # Fresh HDA road class. 255 unavailable, 1 mainline, 2 IC, 3 JC.
  vehicleNaviLinkSpeed @156 :Float32; # Current map link in km/h before camera/event overrides, 0 if unavailable.
  vehicleNaviTemporaryTarget @157 :Float32; # Temporary approach target (km/h) for navigation arbitration only. 0 inactive.

  virtualGear @158 :UInt8; # VirtualShiftTest: gear of the engine mode, 1-8. 0 = the mode is off.
  virtualRpm @159 :Float32; # Engine speed to show and to play. Starts to move 0.2 s after a shift, when the car answers, and is there 0.18 s later. 0 = off.
  virtualShiftTrial @160 :UInt8; # Trial of the last upshift with the gas down, for 2 s: 1 A, 2 B, 3 C. 0 = none.
  virtualShiftAuto @161 :Bool; # D: the gearbox shifts by itself. False while the paddles shift.
  virtualShiftRange @162 :UInt8; # VirtualShiftRange, the revs D uses: 0 eco, 1 normal, 2 sport.

  cancelButtonCount @163 :UInt8; # +1 (wrapping) on every CANCEL press, also while cruiseCancelState is already set
  teslaWheelLaneEvent @164 :Int64; # signed boot ns: negative left, positive right; 0 absent. carrot-wip has it as @151

  struct VehicleNaviExitPoint {
    source @0 :UInt8; # 1 stub (0x09A/0x4B5 branch point), 2 taper (0x094 ptype 16 lane zone start)
    side @1 :UInt8; # stubs: 0 unknown, 1 left, 2 right; tapers: 0
    distance @2 :Float32; # meters from the car (negative once passed)
    length @3 :Float32; # taper length, m (0 for stubs)
  }

  struct TeslaTrafficControl {
    available @0 :Bool;
    valid @1 :Bool;
    sampleMonoTime @2 :UInt64;
    stopLineDistance @3 :Float32; # APP_trafficControl metres; legacy DAS_road is not supported
    light @4 :Light;
    status @5 :Text;

    enum Light {
      unknown @0;
      red @1;
      green @2;
      yellow @3;
    }
  }
  struct VehicleGps {
    available @0 :Bool;
    valid @1 :Bool; # receive/continuity checks, not a decoded satellite fix flag
    latitude @2 :Float64;
    longitude @3 :Float64;
    sampleMonoTime @4 :UInt64;
    headingDeg @5 :Float32; # course derived from consecutive positions
    headingValid @6 :Bool;
  }

  # Optional original vehicle receive signal. Separate from torque/override.
  struct SteeringTouch {
    available @0 :Bool;
    valid @1 :Bool;
    touched @2 :Bool;
    sampleMonoTime @3 :UInt64;
    rawStatus @4 :UInt8;
    rawTouch1 @5 :UInt8;
    rawTouch2 @6 :UInt8;
  }

  # Bind independent radar decoding to the exact CAN batch and ego state used
  # by card. Empty batches still represent a control tick; receiveMonoTime is
  # monotonic and must not be replaced by the later publication timestamp.
  struct RadarInput {
    firstCanMonoTime @0 :UInt64;
    lastCanMonoTime @1 :UInt64;
    canPacketCount @2 :UInt32;
    receiveMonoTime @3 :UInt64;
  }
  struct Tpms {
    fl @0 :Float32;
    fr @1 :Float32;
    rl @2 :Float32;
    rr @3 :Float32;
  }

  struct WheelSpeeds {
    # optional wheel speeds
    fl @0 :Float32;
    fr @1 :Float32;
    rl @2 :Float32;
    rr @3 :Float32;
  }

  struct CruiseState {
    enabled @0 :Bool;
    speed @1 :Float32;
    speedCluster @6 :Float32;  # Set speed as shown on instrument cluster
    available @2 :Bool;
    speedOffset @3 :Float32;
    standstill @4 :Bool;
    nonAdaptive @5 :Bool;
  }

  enum GearShifter {
    unknown @0;
    park @1;
    drive @2;
    neutral @3;
    reverse @4;
    sport @5;
    low @6;
    brake @7;
    eco @8;
    manumatic @9;
  }

  # send on change
  struct ButtonEvent {
    pressed @0 :Bool;
    type @1 :Type;

    enum Type {
      unknown @0;
      leftBlinker @1;
      rightBlinker @2;
      accelCruise @3;
      decelCruise @4;
      cancel @5;
      lkas @6;
      altButton2 @7;
      mainCruise @8;
      setCruise @9;
      resumeCruise @10;
      gapAdjustCruise @11;

      lfaButton @12;
      paddleLeft @13;
      paddleRight @14;
    }
  }

  # deprecated
  errorsDEPRECATED @0 :List(OnroadEventDEPRECATED.EventName);
  brakeLights @19 :Bool;
  steeringRateLimitedDEPRECATED @29 :Bool;
  canMonoTimesDEPRECATED @12: List(UInt64);
  canRcvTimeoutDEPRECATED @49 :Bool;
  eventsDEPRECATED @13 :List(OnroadEventDEPRECATED);
}

# ******* radar state @ 20hz *******

struct RadarData @0x888ad6581cf0aacb {
  errors @3 :Error;
  points @1 :List(RadarPoint);
  radarTrackFlipped @4 :Bool; # frontRadar yRel/yvRel already inverted by RadarTrackFlip
  displayPoints @5 :List(RadarPoint); # 제어 points와 분리한 전체 표시용 객체
  hasDisplayData @6 :Bool; # 표시 스트림 지원 표지: 빈 목록·시작·오류에도 유지

  struct Error {
    canError @0 :Bool;
    radarFault @1 :Bool;
    wrongConfig @2 :Bool;
    radarUnavailableTemporary @3 :Bool;  # radar data is temporarily unavailable due to conditions the car sets
  }

  # similar to LiveTracks
  # is one timestamp valid for all? I think so
  struct RadarPoint {
    trackId @0 :UInt64;  # no trackId reuse

    # these 3 are the minimum required
    dRel @1 :Float32; # m from the front bumper of the car
    yRel @2 :Float32; # m
    vRel @3 :Float32; # m/s

    # these are optional and valid if they are not NaN
    aRel @4 :Float32; # m/s^2
    yvRel @5 :Float32; # m/s

    # some radars flag measurements VS estimates
    measured @6 :Bool;

    vLead @7 :Float32; # m/s
    aLead @8 :Float32; # m/s^2
    jLead @9 :Float32; # m/s^3
    radarSource @10 :RadarSource;
    trackState @11 :UInt8; # radar-native object state; 0 when unavailable
    heading @12 :Float32; # rad, where the object faces, left positive; 0 is ahead or unknown (corner235 only)

    enum RadarSource {
      frontRadar @0;
      scc @1;
      corner235 @2;
      corner180 @3;
      corner430 @4;
    }
  }

  enum ErrorDEPRECATED {
    canError @0;
    fault @1;
    wrongConfig @2;
  }

  # deprecated
  canMonoTimesDEPRECATED @2 :List(UInt64);
  errorsDEPRECATED @0 :List(ErrorDEPRECATED);
}

# ******* car controls @ 100hz *******

struct CarControl {
  # must be true for any actuator commands to work
  enabled @0 :Bool;
  latActive @11: Bool;
  longActive @12: Bool;

  # Final actuator commands
  actuators @6 :Actuators;

  # Blinker controls
  leftBlinker @15: Bool;
  rightBlinker @16: Bool;
  assistantLaneSignalId @18 :Text; # Correlates an eligible voice request with the native indicator output.

  orientationNED @13 :List(Float32);
  angularVelocity @14 :List(Float32);
  currentCurvature @17 :Float32;  # From vehicle model

  cruiseControl @4 :CruiseControl;
  hudControl @5 :HUDControl;

  struct Actuators {
    # lateral commands, mutually exclusive
    torque @2: Float32;  # [0.0, 1.0]
    steeringAngleDeg @3: Float32;
    curvature @7: Float32;

    # longitudinal commands
    accel @4: Float32;  # m/s^2
    longControlState @5: LongControlState;

    # these are only for logging the actual values sent to the car over CAN
    gas @0: Float32;   # [0.0, 1.0]
    brake @1: Float32; # [0.0, 1.0]
    torqueOutputCan @8: Float32;   # value sent over can to the car
    speed @6: Float32;  # m/s

    jerk @9: Float32;  # m/s^3
    aTarget @10: Float32;  # m/s^2
    parallaxActive @12 :Bool; # this command already used the Carrot Cruise policy
    stopObjectActive @11 :Bool; # synthetic signal-stop object included in the generated SCC packet

    # Log only, Hyundai CAN-FD camera SCC with angle control (carOutput, Rust).
    # During stock emergency braking or steering card passes the camera's own
    # steering command on, while steeringAngleDeg keeps ours: controlsd and
    # selfdrived compare that one with the request.
    steeringAngleSentDeg @13 :Float32; # the angle really put on the bus
    stockSteeringSent @14 :Bool;       # it was the stock command

    enum LongControlState @0xe40f3a917d908282{
      off @0;
      pid @1;
      stopping @2;
      starting @3;
    }
  }

  struct CruiseControl {
    cancel @0: Bool;
    resume @1: Bool;
    override @4: Bool;
    speedOverrideDEPRECATED @2: Float32;
    accelOverrideDEPRECATED @3: Float32;
  }

  struct HUDControl {
    speedVisible @0: Bool;
    setSpeed @1: Float32;
    lanesVisible @2: Bool;
    leadVisible @3: Bool;
    visualAlert @4: VisualAlert;
    rightLaneVisible @6: Bool;
    leftLaneVisible @7: Bool;
    rightLaneDepart @8: Bool;
    leftLaneDepart @9: Bool;
    leadDistanceBars @10: Int8;  # 1-3: 1 is closest, 3 is farthest. some ports may utilize 2-4 bars instead

    activeCarrot @11: Int16;
    leadDistance @12: Float32;
    leadRelSpeed @13: Float32;
    leadDPath @14: Float32;
    leadRadar @15: Int16;
    modelDesire @16: Int16;
    atcDistance @17: Float32;
    naviSpeedLimit @18: Int16;  # VW MEB cluster: TMAP 단속카메라/구간단속 제한속도 (kph, 0=없음) -> ACC_Tempolimit + event 5
    naviEventType @19: Int16;   # VW MEB cluster: 0=없음 1=커브 2=교차로 3=분기/출구 4=로터리 5=병목 8=도로제한제어중
    naviEventSpeed @20: Int16;  # VW MEB cluster: 목표속도 kph (커브는 부호=방향: +우/-좌) -> ACC_Event_Wunschgeschw
    leadLimiting @21: Bool;     # VW MEB cluster: 앞차가 속도를 제한 중(xState lead) -> 앞차 하이라이트 우선

    driverMonitoringAlert @22: UInt8;  # 0=none, 1=initial, 2=audible, 3=terminal; fresh enabled DM only
    physicalBlinkerHold @23: UInt8;  # 0=legacy, 1=release, 2=left hold, 3=right hold; fresh USB-CAN lease
    signalStopObject @24 :Bool; # request only; final SCC interlocks own application
    # joongyu01: @24..@27 until carrot-wip took @24 (2026-11-09)
    trafficState @25: Int16;  # longitudinalPlan.trafficState: 0=off, 1=red, 2=green
    latHudState @26: UInt8;  # 0=lat off, 1=laneless, 2=lane mode, 3=angle error > 3 deg for 0.3 s, 4=saturated
    desiredDistance @27: Float32;  # longitudinalPlan.desiredDistance (m): the gap openpilot keeps, cluster target ring
    alertType @28: Text;  # selfdriveState.alertType ("eventName/eventType"): cluster text popups

    # not used with the dash, TODO: separate structs for dash UI and device UI
    audibleAlert @5: AudibleAlert;

    enum VisualAlert {
      # these are the choices from the Honda
      # map as good as you can for your car
      none @0;
      fcw @1;
      steerRequired @2;
      brakePressed @3;
      wrongGear @4;
      seatbeltUnbuckled @5;
      speedTooHigh @6;
      ldw @7;
    }

    enum AudibleAlert {
      none @0;

      engage @1;
      disengage @2;
      refuse @3;

      warningSoft @4;
      warningImmediate @5;

      prompt @6;
      promptRepeat @7;
      promptDistracted @8;

      longEngaged @10;
      longDisengaged @11;
      trafficSignGreen @12;
      trafficSignChanged @13;
      laneChange @14;
      stopping @15;
      autoHold @16;
      engage2 @17;
      disengage2 @18;
      trafficError @19;
      bsdWarning @20;
      speedDown @21;
      stopStop @22;
      audioTurn @9;
      reverseGear @23;
      audio1 @24;
      audio2 @25;
      audio3 @26;
      audio4 @27;
      audio5 @28;
      audio6 @29;
      audio7 @30;
      audio8 @31;
      audio9 @32;
      audio10 @33;

      nnff @34;
      radarCutin @35;
      radarStationaryLead @36;
      systemReady @37;
    }
  }

  gasDEPRECATED @1 :Float32;
  brakeDEPRECATED @2 :Float32;
  steeringTorqueDEPRECATED @3 :Float32;
  activeDEPRECATED @7 :Bool;
  rollDEPRECATED @8 :Float32;
  pitchDEPRECATED @9 :Float32;
  actuatorsOutputDEPRECATED @10 :Actuators;
}

struct CarOutput {
  # Any car specific rate limits or quirks applied by
  # the CarController are reflected in actuatorsOutput
  # and matches what is sent to the car
  actuatorsOutput @0 :CarControl.Actuators;
}

# ****** car param ******

struct CarParams {
  brand @0 :Text;  # Designates which group a platform falls under. Each folder in opendbc/car is assigned one brand string
  carFingerprint @1 :Text;
  fuzzyFingerprint @55 :Bool;

  notCar @66 :Bool;  # flag for non-car robotics platforms

  pcmCruise @3 :Bool;        # is openpilot's state tied to the PCM's cruise state?
  enableDsu @5 :Bool;        # driving support unit
  enableBsm @56 :Bool;       # blind spot monitoring
  flags @64 :UInt32;         # flags for car specific quirks
  alphaLongitudinalAvailable @71 :Bool;
  extFlags @78 :UInt32;     # carrot ext car flags

  minEnableSpeed @7 :Float32;
  minSteerSpeed @8 :Float32;
  steerAtStandstill @77 :Bool;  # is steering available at standstill? just check if it faults
  safetyConfigs @62 :List(SafetyConfig);
  alternativeExperience @65 :Int16;      # panda flag for features like no disengage on gas

  # Car docs fields, not used for control
  maxLateralAccel @68 :Float32;
  autoResumeSng @69 :Bool;               # describes whether car can resume from a stop automatically

  # things about the car in the manual
  mass @17 :Float32;            # [kg] curb weight: all fluids no cargo
  wheelbase @18 :Float32;       # [m] distance from rear axle to front axle
  centerToFront @19 :Float32;   # [m] distance from center of mass to front axle
  steerRatio @20 :Float32;      # [] ratio of steering wheel angle to front wheel angle
  steerRatioRear @21 :Float32;  # [] ratio of steering wheel angle to rear wheel angle (usually 0)

  # things we can derive
  rotationalInertia @22 :Float32;    # [kg*m2] body rotational inertia
  tireStiffnessFactor @72 :Float32;  # scaling factor used in calculating tireStiffness[Front,Rear]
  tireStiffnessFront @23 :Float32;   # [N/rad] front tire coeff of stiff
  tireStiffnessRear @24 :Float32;    # [N/rad] rear tire coeff of stiff

  longitudinalTuning @25 :LongitudinalPIDTuning;
  lateralParams @48 :LateralParams;
  lateralTuning :union {
    pid @26 :LateralPIDTuning;
    indiDEPRECATED @27 :LateralINDITuning;
    lqrDEPRECATED @40 :LateralLQRTuning;
    torque @67 :LateralTorqueTuning;
  }

  steerLimitAlert @28 :Bool;
  steerLimitTimer @47 :Float32;  # time before steerLimitAlert is issued

  vEgoStopping @29 :Float32; # Speed at which the car goes into stopping state
  vEgoStarting @59 :Float32; # Speed at which the car goes into starting state
  steerControlType @34 :SteerControlType;
  radarUnavailable @35 :Bool; # True when radar objects aren't visible on CAN or aren't parsed out
  stopAccel @60 :Float32; # Required acceleration to keep vehicle stationary
  stoppingDecelRate @52 :Float32; # m/s^2/s while trying to stop
  startAccel @32 :Float32; # Required acceleration to get car moving
  startingState @70 :Bool; # Does this car make use of special starting state

  steerActuatorDelay @36 :Float32; # Steering wheel actuator delay in seconds
  longitudinalActuatorDelay @58 :Float32; # Gas/Brake actuator delay in seconds
  openpilotLongitudinalControl @37 :Bool; # is openpilot doing the longitudinal control?
  carVin @38 :Text; # VIN number queried during fingerprinting
  dashcamOnly @41: Bool;
  passive @73: Bool;   # is openpilot in control?
  transmissionType @43 :TransmissionType;
  carFw @44 :List(CarFw);

  radarDelay @74 :Float32;
  fingerprintSource @49: FingerprintSource;
  networkLocation @50 :NetworkLocation;  # Where Panda/C2 is integrated into the car's CAN network

  wheelSpeedFactor @63 :Float32; # Multiplier on wheels speeds to computer actual speeds

  secOcRequired @75 :Bool;  # Car requires SecOC message authentication to operate
  secOcKeyAvailable @76 :Bool;  # Stored SecOC key loaded from params

  struct SafetyConfig {
    safetyModel @0 :SafetyModel;
    safetyParam @3 :UInt16;
    safetyParamDEPRECATED @1 :Int16;
    safetyParam2DEPRECATED @2 :UInt32;
  }

  struct LateralParams {
    torqueBP @0 :List(Int32);
    torqueV @1 :List(Int32);
  }

  struct LateralPIDTuning {
    kpBP @0 :List(Float32);
    kpV @1 :List(Float32);
    kiBP @2 :List(Float32);
    kiV @3 :List(Float32);
    kf @4 :Float32;
  }

  struct LateralTorqueTuning {
    useSteeringAngle @0 :Bool;
    kp @1 :Float32;
    ki @2 :Float32;
    friction @3 :Float32;
    kf @4 :Float32;
    steeringAngleDeadzoneDeg @5 :Float32;
    latAccelFactor @6 :Float32;
    latAccelOffset @7 :Float32;
  }

  struct LongitudinalPIDTuning {
    kpBP @0 :List(Float32);
    kpV @1 :List(Float32);
    kiBP @2 :List(Float32);
    kiV @3 :List(Float32);
    kf @6 :Float32;
    deadzoneBPDEPRECATED @4 :List(Float32);
    deadzoneVDEPRECATED @5 :List(Float32);
  }

  struct LateralINDITuning {
    outerLoopGainBP @4 :List(Float32);
    outerLoopGainV @5 :List(Float32);
    innerLoopGainBP @6 :List(Float32);
    innerLoopGainV @7 :List(Float32);
    timeConstantBP @8 :List(Float32);
    timeConstantV @9 :List(Float32);
    actuatorEffectivenessBP @10 :List(Float32);
    actuatorEffectivenessV @11 :List(Float32);

    outerLoopGainDEPRECATED @0 :Float32;
    innerLoopGainDEPRECATED @1 :Float32;
    timeConstantDEPRECATED @2 :Float32;
    actuatorEffectivenessDEPRECATED @3 :Float32;
  }

  struct LateralLQRTuning {
    scale @0 :Float32;
    ki @1 :Float32;
    dcGain @2 :Float32;

    # State space system
    a @3 :List(Float32);
    b @4 :List(Float32);
    c @5 :List(Float32);

    k @6 :List(Float32);  # LQR gain
    l @7 :List(Float32);  # Kalman gain
  }

  enum SafetyModel {
    silent @0;
    hondaNidec @1;
    toyota @2;
    elm327 @3;
    gm @4;
    hondaBoschGiraffe @5;
    ford @6;
    cadillac @7;
    hyundai @8;
    chrysler @9;
    tesla @10;
    subaru @11;
    gmPassive @12;
    mazda @13;
    nissan @14;
    volkswagen @15;
    toyotaIpas @16;
    allOutput @17;
    gmAscm @18;
    noOutput @19;  # like silent but without silent CAN TXs
    hondaBosch @20;
    volkswagenPq @21;
    subaruPreglobal @22;  # pre-Global platform
    hyundaiLegacy @23;
    hyundaiCommunity @24;
    volkswagenMlb @25;
    hongqi @26;
    body @27;
    hyundaiCanfd @28;
    volkswagenMqbEvo @29;
    chryslerCusw @30;
    psa @31;
    fcaGiorgio @32;
    rivian @33;
    volkswagenMeb @34;
  }

  enum SteerControlType {
    torque @0;
    angle @1;

    curvatureDEPRECATED @2;
  }

  enum TransmissionType {
    unknown @0;
    automatic @1;  # Traditional auto, including DSG
    manual @2;  # True "stick shift" only
    direct @3;  # Electric vehicle or other direct drive
    cvt @4;
  }

  struct CarFw {
    ecu @0 :Ecu;
    fwVersion @1 :Data;
    address @2 :UInt32;
    subAddress @3 :UInt8;
    responseAddress @4 :UInt32;
    request @5 :List(Data);
    brand @6 :Text;
    bus @7 :UInt8;
    logging @8 :Bool;
    obdMultiplexing @9 :Bool;
  }

  enum Ecu {
    eps @0;
    abs @1;
    fwdRadar @2;
    fwdCamera @3;
    engine @4;
    unknown @5;
    transmission @8; # Transmission Control Module
    hybrid @18; # hybrid control unit, e.g. Chrysler's HCP, Honda's IMA Control Unit, Toyota's hybrid control computer
    srs @9; # airbag
    gateway @10; # can gateway
    hud @11; # heads up display
    combinationMeter @12; # instrument cluster
    electricBrakeBooster @15;
    shiftByWire @16;
    adas @19;
    cornerRadar @21;
    hvac @20;
    parkingAdas @7;  # parking assist system ECU, e.g. Toyota's IPAS, Hyundai's RSPA, etc.
    epb @22;  # electronic parking brake
    telematics @23;
    body @24;  # body control module

    # Toyota only
    dsu @6;

    # Honda only
    vsa @13; # Vehicle Stability Assist
    programmedFuelInjection @14;

    debug @17;
  }

  enum FingerprintSource {
    can @0;
    fw @1;
    fixed @2;
  }

  enum NetworkLocation {
    fwdCamera @0;  # Standard/default integration at LKAS camera
    gateway @1;    # Integration at vehicle's CAN gateway
  }

  enableGasInterceptorDEPRECATED @2 :Bool;
  enableCameraDEPRECATED @4 :Bool;
  enableApgsDEPRECATED @6 :Bool;
  steerRateCostDEPRECATED @33 :Float32;
  isPandaBlackDEPRECATED @39 :Bool;
  hasStockCameraDEPRECATED @57 :Bool;
  safetyParamDEPRECATED @10 :Int16;
  safetyModelDEPRECATED @9 :SafetyModel;
  safetyModelPassiveDEPRECATED @42 :SafetyModel = silent;
  minSpeedCanDEPRECATED @51 :Float32;
  communityFeatureDEPRECATED @46: Bool;
  startingAccelRateDEPRECATED @53 :Float32;
  steerMaxBPDEPRECATED @11 :List(Float32);
  steerMaxVDEPRECATED @12 :List(Float32);
  gasMaxBPDEPRECATED @13 :List(Float32);
  gasMaxVDEPRECATED @14 :List(Float32);
  brakeMaxBPDEPRECATED @15 :List(Float32);
  brakeMaxVDEPRECATED @16 :List(Float32);
  directAccelControlDEPRECATED @30 :Bool;
  maxSteeringAngleDegDEPRECATED @54 :Float32;
  longitudinalActuatorDelayLowerBoundDEPRECATED @61 :Float32;
  stoppingControlDEPRECATED @31 :Bool; # Does the car allow full control even at lows speeds when stopping
  radarTimeStep @45: Float32;  # time delta between radar updates, 20Hz is very standard
}
