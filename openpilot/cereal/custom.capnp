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
	stockJunctionTargetSpeed @54 : Float32; # unrounded cruise cap, km/h; 0 for other sources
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

# CCNC cluster display tracks. Layout is shared with the Rust wire encoder.
struct CcncMap @0xdb749e23fb25839c {
  radarLogMonoTime @0 :UInt64;
  generation @1 :UInt32;
  status @2 :UInt8;
  egoLaneCoord @3 :Float32;
  valid @4 :Bool;
  slots @5 :List(Slot);
  laneWidth @6 :Float32;

  struct Slot {
    vid @0 :UInt32;
    distance @1 :Float32;
    lateral @2 :Float32;
    detect @3 :UInt8;
    laneCoordRel @4 :Float32;
    vRel @5 :Float32;
    kind @6 :UInt8;
    kindConfirmed @7 :Bool;
    present @8 :Bool;
    vision @9 :UInt8;
    kindWanted @10 :Bool;
  }
}

# CCNC side-camera detections and later classification replies.
struct CcncVision @0xabe8f5f35518004f {
  frameId @0 :UInt32;
  view @1 :UInt8;
  status @2 :UInt16;
  timestampSof @3 :UInt64;
  processingMs @4 :Float32;
  rpyCalibRoll @5 :Float32;
  rpyCalibPitch @6 :Float32;
  rpyCalibYaw @7 :Float32;
  wideFromDeviceRoll @8 :Float32;
  wideFromDevicePitch @9 :Float32;
  wideFromDeviceYaw @10 :Float32;
  height @11 :Float32;
  nightCorrected @12 :Bool;
  frameMonoTime @13 :UInt64;
  boxes @14 :List(Box);
  kinds @15 :List(Kind);

  struct Box {
    x1 @0 :Float32;
    y1 @1 :Float32;
    x2 @2 :Float32;
    y2 @3 :Float32;
    confidence @4 :Float32;
    classId @5 :UInt8;
    cut @6 :Bool;
  }

  struct Kind {
    frameMonoTime @0 :UInt64;
    view @1 :UInt8;
    kind @2 :UInt8;
    x1 @3 :Float32;
    y1 @4 :Float32;
    x2 @5 :Float32;
    y2 @6 :Float32;
    prob @7 :Float32;
  }
}

struct CustomReserved6 @0xf98d843bfd7004a3 {
}

struct CustomReserved7 @0xb86e6369214c01c8 {
}

struct CustomReserved8 @0xf416ec09499d9d19 {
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

struct CustomReserved19 @0xa4f1eb3323f5f582 {
}
