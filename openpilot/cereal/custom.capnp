using Cxx = import "/include/c++.capnp";
$Cxx.namespace("cereal");

@0xb526ba661d550a59;

# custom.capnp: a home for empty structs reserved for custom forks
# These structs are guaranteed to remain reserved and empty in mainline
# cereal, so use these if you want custom events in your fork.

# DO rename the structs
# DON'T change the identifier (e.g. @0x81c2f05a394cf4af)

# you can rename the struct, but don't change the identifier
struct CarrotMan @0x81c2f05a394cf4af {
	activeCarrot @0 : Int32;
	nRoadLimitSpeed @1 : Int32;
	remote @2 : Text;
	xSpdType @3 : Int32;
	xSpdLimit @4 : Int32;
	xSpdDist @5 : Int32;
	xSpdCountDown @6 : Int32;
	xTurnInfo @7 : Int32;
	xDistToTurn @8 : Int32;
	xTurnCountDown @9 : Int32;
	atcType @10 : Text;
	vTurnSpeed @11 : Int32;
	szPosRoadName @12 : Text;
	szTBTMainText @13 : Text;
	desiredSpeed @14 : Int32;
	desiredSource @15 : Text;
	carrotCmdIndex @16 : Int32;
	carrotCmd @17 : Text;
	carrotArg @18 : Text;
	xPosLat @19 : Float32;
	xPosLon @20 : Float32;
	xPosAngle @21 : Float32;
	xPosSpeed @22 : Float32;
	trafficState @23 : Int32;
	nGoPosDist @24 : Int32;
	nGoPosTime @25 : Int32;
	szSdiDescr @26 : Text;
	naviPaths @27 : Text;
	leftSec @28 : Int32;
	vehicleNaviActive @29 : Bool;
	vehicleNaviSpeed @30 : Int32;
	vehicleNaviSectionActive @31 : Bool;
	vehicleNaviAvailable @32 : Bool;
	# Fork diagnostics: append after upstream vehicle-navigation fields.
	naviOwner @33 : Text;
	naviSessionId @34 : Text;
	naviSequence @35 : UInt64;
	naviOwnerAgeMs @36 : Int32;
	naviSafetyAgeMs @37 : Int32;
	naviLifecycle @38 : Text;
	naviControlAllowed @39 : Bool;
	naviSafetyRejection @40 : Text;
	decelProvider @41 : Text;
	decelReason @42 : Text;
	# Upstream GPS additions append here to preserve existing fork wire ordinals.
	positionFixMonoTime @43 :UInt64;
	positionMonoTime @44 :UInt64;
	positionSource @45 :Text;
	positionHeadingValid @46 :Bool;
	atcLanes @47 :Text;
	# Stock-navigation curve and junction outputs (appended to preserve fork wire ordinals).
	vehicleNaviCurveCurrentSpeed @48 : Float32;
	vehicleNaviCurveIsRamp @49 : Bool;
	vehicleNaviJunctionType @50 : UInt8;
	vehicleNaviJunctionSide @51 : UInt8;
	vehicleNaviJunctionDistance @52 : Int32;
	externalRouteActive @53 : Bool; # connected Carrot TBT/route owner; excludes Waze speed-only input
	vehicleNaviAtcActive @54 : Bool; # current ATC guidance comes from stock navigation (joongyu01 @43)
	externalNavigationConnected @55 : Bool; # includes idle apps and Waze, independent of junction display (joongyu01 @44)
}

struct CarrotNaviState @0xaedffd8f31e7b55d {
	schemaVersion @0 :UInt16;
	generation @1 :UInt64;
	sessionId @2 :Text;
	publishMonoTimeNanos @3 :UInt64;
	connected @4 :Bool;
	vehicle @5 :Vehicle;
	guidanceCurrent @6 :Guidance;
	guidanceNext @7 :Guidance;
	laneCurrent @8 :Lane;
	laneAhead @9 :List(Lane);
	speed @10 :Speed;
	trafficSignal @11 :TrafficSignal;
	crossroad @12 :Crossroad;
	route @13 :Route;
	navigationStatus @14 :NavigationStatus;

	struct ItemMeta {
		present @0 :Bool;
		sequence @1 :UInt64;
		sourceTimestampMillis @2 :UInt64;
		receivedMonoTimeNanos @3 :UInt64;
	}

	struct Vehicle {
		meta @0 :ItemMeta;
		latitude @1 :Float64;
		longitude @2 :Float64;
		headingDeg @3 :Float32;
		speedKph @4 :Float32;
		roadName @5 :Text;
		virtualGps @6 :Bool;
	}

	struct Guidance {
		meta @0 :ItemMeta;
		distanceM @1 :Int32;
		timeSec @2 :Int32;
		turnType @3 :Int32;
		roadName @4 :Text;
		mainText @5 :Text;
		nearDirection @6 :Text;
		midDirection @7 :Text;
		farDirection @8 :Text;
		pointValid @9 :Bool;
		latitude @10 :Float64;
		longitude @11 :Float64;
	}

	struct Lane {
		meta @0 :ItemMeta;
		count @1 :Int16;
		distanceM @2 :Int32;
		visible @3 :Bool;
		lanePlay @4 :Bool;
		currentLane @5 :Int16;
		turnCode @6 :Int32;
		turnInfo @7 :List(Int16);
		etcInfo @8 :List(Int16);
		available @9 :List(Int16);
		guideLineColor @10 :Int16;
		roadCategory @11 :Int16;
		voiceCode @12 :Int16;
		roadCategoryValid @13 :Bool; # explicit source field, not the default zero
	}

	struct Speed {
		meta @0 :ItemMeta;
		currentKph @1 :Float32;
		roadLimitValid @2 :Bool;
		roadLimitKph @3 :Int16;
		sdiPresent @4 :Bool;
		sdiType @5 :Int32;
		sdiDistanceM @6 :Int32;
		sdiSpeedLimitKph @7 :Int16;
		sectionPresent @8 :Bool;
		sectionActive @9 :Bool;
		sectionSpeedLimitKph @10 :Int16;
		sectionAverageKph @11 :Float32;
		sectionOverallAverageKph @12 :Float32;
		sectionRemainingDistanceM @13 :Float32;
		sectionRemainingTimeSec @14 :Int32;
		sectionProgress @15 :Float32;
		sectionSuspended @16 :Bool;
		sectionOffRoute @17 :Bool;
		sdiSectionType @18 :Int32;
		sdiBlockType @19 :Int32;
		sdiBlockSpeedKph @20 :Int16;
		sdiBlockDistanceM @21 :Int32;
		secondarySdiPresent @22 :Bool;
		secondarySdiType @23 :Int32;
		secondarySdiDistanceM @24 :Int32;
		secondarySdiSpeedLimitKph @25 :Int16;
		secondarySdiSectionType @26 :Int32;
		secondarySdiBlockType @27 :Int32;
		secondarySdiBlockSpeedKph @28 :Int16;
		secondarySdiBlockDistanceM @29 :Int32;
	}

	struct TrafficSignal {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		source @3 :Text;
		redValid @4 :Bool;
		redOn @5 :Bool;
		redRemainSec @6 :Int16;
		leftValid @7 :Bool;
		leftOn @8 :Bool;
		leftRemainSec @9 :Int16;
		greenValid @10 :Bool;
		greenOn @11 :Bool;
		greenRemainSec @12 :Int16;
		rightValid @13 :Bool;
		rightOn @14 :Bool;
		rightRemainSec @15 :Int16;
		uturnValid @16 :Bool;
		uturnOn @17 :Bool;
		uturnRemainSec @18 :Int16;
		uiCounterValid @19 :Bool;
		uiCounterRemainSec @20 :Int16;
	}

	struct Crossroad {
		meta @0 :ItemMeta;
		visible @1 :Bool;
		distanceM @2 :Int32;
		imageCode @3 :Int32;
		imageUrl @4 :Text;
	}

	struct Coordinate {
		latitude @0 :Float64;
		longitude @1 :Float64;
	}

	struct Route {
		meta @0 :ItemMeta;
		remainingDistanceM @1 :Int32;
		remainingTimeSec @2 :Int32;
		movedDistanceM @3 :Int32;
		movedTimeSec @4 :Int32;
		totalDistanceM @5 :Int32;
		polyline @6 :List(Coordinate);
	}

	struct NavigationStatus {
		meta @0 :ItemMeta;
		mode @1 :Text;
		guidanceActive @2 :Bool;
		offRoute @3 :Bool;
		routePresent @4 :Bool;
	}
}

struct CarrotNaviMedia @0xf35cc4560bbf6ec2 {
	schemaVersion @0 :UInt16;
	sessionId @1 :Text;
	kind @2 :Text;
	name @3 :Text;
	sequence @4 :UInt64;
	sourceTimestampMillis @5 :UInt64;
	receivedMonoTimeNanos @6 :UInt64;
	present @7 :Bool;
	messageType @8 :UInt8;
	formatOrReason @9 :UInt8;
	flags @10 :UInt16;
	width @11 :UInt16;
	height @12 :UInt16;
	reason @13 :Text;
	payload @14 :Data;
}

# NOO input v0 (drivingd `noo.rs`): the 47 navigation floats a NOO model gets
# with NavModelCommand 2, logged at 5 Hz while navigation or the recognizer is
# alive so the device vector can be checked against the offline builder.
struct NooInput @0xda96579883444c35 {
	version @0 :UInt8;
	navModelCommand @1 :Int8;
	vector @2 :List(Float32);
	naviPresent @3 :Bool;
	recogPresent @4 :Bool;
}

# NOO auxiliary outputs (drivingd `noo_aux.rs`) from a model with the
# `noo_aux` output slice: the 17 raw values, the light and a stop line
# distance dead-reckoned between sightings, every model frame.
struct NooAux @0x80ae746ee2596b11 {
	version @0 :UInt8;
	frameId @1 :UInt32;
	raw @2 :List(Float32);
	# CLOCK_BOOTTIME ns, the clock of the stop-line constraint.
	sampleBootTime @3 :UInt64;
	# 0 none, 1 red, 2 green, 3 yellow, after route turn rules.
	light @4 :UInt8;
	modelLight @5 :UInt8;
	lightProb @6 :Float32;
	redProb @7 :Float32;
	greenProb @8 :Float32;
	yellowProb @9 :Float32;
	leftArrowProb @10 :Float32;
	stopLineProb @11 :Float32;
	stopLineModel @12 :Float32;
	# Filtered stop line distance (m), NaN when none.
	stopLineDistance @13 :Float32;
	stopLineAge @14 :Float32;
	crosswalkProb @15 :Float32;
	crosswalkDistance @16 :Float32;
	turn @17 :Int8;
	# Lane lines from the aux head, smoothed (~0.7 s): 0 unknown, 1 dashed, 2 solid, 3 yellow.
	leftLine @18 :UInt8;
	rightLine @19 :UInt8;
	# A solid or yellow line on that side: automatic lane changes toward it wait (NooLaneLineGuard).
	leftBlock @20 :Bool;
	rightBlock @21 :Bool;
	# Smoothed probabilities: left solid, left dashed, right solid, right dashed, left yellow, right yellow, blue.
	lineProbs @22 :List(Float32);
	# Estimated lane from the left (1-based, 0 unknown): yellow line on the left = 1, right edge = TMAP count,
	# then counted lane changes.  Logged only.
	laneIndex @23 :Int8;
	# 0 none, 1 left yellow, 2 right edge, 3 counted lane change.
	laneIndexSource @24 :UInt8;
	laneIndexAge @25 :Float32;
	# TMAP lane count and lane (carrotNavi.laneCurrent), 0 unknown.
	mapLaneCount @26 :Int8;
	mapLane @27 :Int8;
	# Lane changes completed this drive (left negative), as counted by drivingd.
	laneChanges @28 :Int16;
	# Where the light fields above come from: 0 the NOO head, 1 the traffic light recognizer
	# (xiaoge `light`, NooLightVision) while its frames are under 1 s old.
	lightSource @29 :UInt8;
	# The recognizer's light when used (-1 unsure or a first red, 0 none, 1 red, 2 green, 3 yellow)
	# and its age in seconds (NaN when not used).
	visionLight @30 :Int8;
	visionAge @31 :Float32;
	# Optional KR47 v1 diagnostic tail, keyed by frameId. Empty for other models.
	# Original / final lateral acceleration, reduction fraction, command gate,
	# path departure, lane reacquisition, lead evidence, continuation, route valid, version.
	krLateral @32 :List(Float32);
	# The 47 floats supplied to this inference. The separate nooInput v0 is unchanged.
	krNavigation @33 :List(Float32);
}

# plannerd stop-line decision from `nooAux` (NooSignalStop 1).
struct NooStop @0xa5cd762cd951a455 {
	enabled @0 :Bool;
	active @1 :Bool;
	hold @2 :Bool;
	warn @3 :Bool;
	fault @4 :Bool;
	distance @5 :Float32;
	requiredDecel @6 :Float32;
	reason @7 :Text;
	light @8 :UInt8;
	stopLineDistance @9 :Float32;
	vEgo @10 :Float32;
}

struct WorldViewState @0xf98d843bfd7004a3 {
  connected @0 :Bool;
  negotiated @1 :Bool;
  alignState @2 :Alignment;
  mapHash @3 :UInt64;
  linkRow @4 :Int32;
  laneProb @5 :UInt8;
  latStdCm @6 :UInt16;
  lonStdCm @7 :UInt16;
  flashState @8 :Flash;
  nLanes @9 :UInt8;
  nAgents @10 :UInt8;
  nElements @11 :UInt8;
  activeMode @12 :UInt8;
  rejectReason @13 :Text;
  frameId @14 :UInt32;
  session @15 :UInt32;
  enum Alignment { locked @0; coarse @1; lost @2; }
  enum Flash { idle @0; approach @1; check @2; proceed @3; }
}

struct WorldViewPlan @0xb86e6369214c01c8 {
  valid @0 :Bool;
  activeLat @1 :Bool;
  activeLon @2 :Bool;
  activeLaneChange @3 :Bool;
  frameId @4 :UInt32;
  inferUs @5 :UInt32;
  backendCode @6 :UInt8;
  bestMode @7 :UInt8;
  intent @8 :Intent;
  stopReason @9 :UInt8;
  desiredCurvature @10 :Float32;
  desiredAccel @11 :Float32;
  trajX @12 :List(Float32);
  trajY @13 :List(Float32);
  trajV @14 :List(Float32);
  safetyBlocked @15 :Bool;
  rejectReason @16 :Text;
  captureNs @17 :UInt64;
  enum Intent { keep @0; lcLeft @1; lcRight @2; turnLeft @3; turnRight @4; stopYield @5; }
}

struct WorldViewCanWatchdog @0xf416ec09499d9d19 {
  longActive @0 :Bool;
  latActive @1 :Bool;
  planATarget @2 :Float32;
  ctrlAccel @3 :Float32;
  canAReqValue @4 :Float32;
  canAReqRaw @5 :Float32;
  canAddr @6 :UInt32;
  aEgo @7 :Float32;
  dvDt @8 :Float32;
  brakeIgnored @9 :Bool;
  resumeIgnored @10 :Bool;
  steerIgnored @11 :Bool;
  steerOpposite @12 :Bool;
  unexpectedBrake @13 :Bool;
  aEgoSuspect @14 :Bool;
  brakeLagMs @15 :UInt32;
  alertsMask @16 :UInt32;
  brakeSuspect @17 :Bool;
  canTime @18 :UInt64;
  canBus @19 :UInt8;
  canMode @20 :UInt8;
  stopReq @21 :Bool;
  fresh @22 :Bool;
  vEgo @23 :Float32;
  curvature @24 :Float32;
  desiredCurvature @25 :Float32;
}

struct CustomReserved9 @0xa1680744031fdb2d {
}

struct CustomReserved10 @0xcb9fd56c7057593a {
}

struct CustomReserved11 @0xc2243c65e0340384 {
}

struct CustomReserved12 @0x9ccdc8676701b412 {
}

struct CustomReserved13 @0xcd96dafb67a082d0 {
}

struct CustomReserved14 @0xb057204d7deadf3f {
}

struct CustomReserved15 @0xbd443b539493bc68 {
}

struct CustomReserved16 @0xfc6241ed8877b611 {
}

struct CustomReserved17 @0xa30662f84033036c {
}

struct CustomReserved18 @0xc86a3d38d13eb3ef {
}

# BLE ELM327 OBD dongle (selfdrive/carrot/obd/obdd.py, param ObdBleDongle). Display/logging only, never read by controls.
struct ObdTire {
  pressurePsi @0 :Float32;
  temperatureC @1 :Float32;
}

# One ELM327 response payload after the 62 xx xx echo, so old logs can be re-decoded when an offset is corrected.
struct ObdRaw {
  ecu @0 :UInt16;       # request header, e.g. 0x7A0
  did @1 :UInt16;       # UDS 0x22 data identifier, e.g. 0xC00B; 0xF400 | pid = OBD Mode 01 PID from 0x7E0 (non-EV cars)
  data @2 :Data;
  monoTime @3 :UInt64;  # monotonic ns when the response arrived
}

struct ObdData @0xa4f1eb3323f5f582 {
  state @0 :Text;            # off | waiting (car not identified yet) | radio | searching | connecting | polling | error:<why>
  connected @1 :Bool;
  tires @2 :List(ObdTire);   # FL, FR, RL, RR; empty until the first read
  tiresMonoTime @3 :UInt64;  # monotonic ns of the last good 7A0 22C00B
  # Unknown or unread values are NaN and lists are empty (cellVoltageMaxNo/MinNo: 0, cells count from 1).
  socBms @4 :Float32;
  socDisplay @5 :Float32;
  soh @6 :Float32;
  packVoltage @7 :Float32;   # V
  packCurrent @8 :Float32;   # A, + discharge
  packPower @9 :Float32;     # kW
  battTempMax @10 :Float32;
  battTempMin @11 :Float32;
  battHeaterTemp @12 :Float32;
  moduleTemps @13 :List(Float32);
  availChargePower @14 :Float32;     # kW
  availDischargePower @15 :Float32;  # kW
  cellVoltageMax @16 :Float32;
  cellVoltageMaxNo @17 :UInt8;
  cellVoltageMin @18 :Float32;
  cellVoltageMinNo @19 :UInt8;
  cellVoltages @20 :List(Float32);
  cumEnergyCharged @21 :Float32;     # kWh
  cumEnergyDischarged @22 :Float32;  # kWh
  cumChargeAh @23 :Float32;
  cumDischargeAh @24 :Float32;
  operatingHours @25 :Float32;
  isolationKohm @26 :Float32;
  auxBatteryVoltage @27 :Float32;
  motorRpmFront @28 :Float32;
  motorRpmRear @29 :Float32;
  motorTorque @30 :Float32;          # Nm
  dcLinkVoltage @31 :Float32;
  inverterCapVoltage @32 :Float32;
  mcuTemp @33 :Float32;
  remainingEnergy @34 :Float32;      # kWh
  indoorTemp @35 :Float32;
  outdoorTemp @36 :Float32;
  requestedChargeCurrent @37 :Float32;
  raw @38 :List(ObdRaw);     # every response received since the previous message
  # 7E4 220135/220136 per-module figure in %, as the owner's logger (det_m01..32): 100.0 = new, lower = more worn.
  moduleDeterioration @39 :List(Float32);  # modules 1..32 (6 cells each); NaN for a half not read
  deteriorationMax @40 :Float32;           # highest module % (least worn)
  deteriorationMaxCellNo @41 :UInt8;       # 220105 byte 30 (Torque "Minimum Deterioration Cell No"); 0 unknown
  deteriorationMin @42 :Float32;           # lowest module % (most worn)
  deteriorationMinCellNo @43 :UInt8;       # 220105 byte 27 (Torque "Maximum Deterioration Cell No"); 0 unknown
  # Read set by car (obdd profile_of, from CarParams): "ev" = Hyundai/Kia EV (fields above), "ice" = every other car
  # (SAE J1979 Mode 01 from 0x7E0 below, plus tires/indoor/outdoor); "" before the first connect.
  profile @44 :Text;
  engineRpm @45 :Float32;             # rpm
  coolantTemp @46 :Float32;           # degC
  engineLoad @47 :Float32;            # % (calculated load)
  intakeAirTemp @48 :Float32;         # degC
  fuelLevel @49 :Float32;             # %
  controlModuleVoltage @50 :Float32;  # V
  ambientAirTemp @51 :Float32;        # degC
}
