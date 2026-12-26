//! The field lists of `realtime/compact_state.py`, in its order. Programs outside
//! the web decode these bytes by position: only ever append at the end of a list.
//! `integration-tests/feeds.py` compares every service with the Python encoder.
use super::{Schema, Spec::*};

const MODEL_LEAD: Schema = &[
    (&["prob"], F32),
    (&["x"], UnsignedCm),
    (&["y"], FirstF32),
    (&["v"], FirstF32),
];

const MODEL_VELOCITY: Schema = &[(&["x"], Cm)];

const NAVI_CROSSROAD: Schema = &[
    (&["visible"], Bool),
    (&["distanceM"], I32),
    (&["imageCode"], I32),
];

const NAVI_GUIDANCE: Schema = &[
    (&["meta", "present"], Bool),
    (&["distanceM"], I32),
    (&["timeSec"], I32),
    (&["turnType"], I32),
    (&["roadName"], Text),
    (&["mainText"], Text),
    (&["pointValid"], Bool),
    (&["latitude"], F64),
    (&["longitude"], F64),
];

const NAVI_LANE: Schema = &[
    (&["meta", "present"], Bool),
    (&["count"], I16),
    (&["distanceM"], I32),
    (&["visible"], Bool),
    (&["available"], I16s),
];

const NAVI_ROUTE: Schema = &[
    (&["meta", "present"], Bool),
    (&["remainingDistanceM"], I32),
    (&["remainingTimeSec"], I32),
    (&["movedDistanceM"], I32),
    (&["totalDistanceM"], I32),
    (&["polyline"], Coordinates),
];

const NAVI_SIGNAL: Schema = &[
    (&["visible"], Bool),
    (&["distanceM"], I32),
    (&["redValid"], Bool),
    (&["redOn"], Bool),
    (&["redRemainSec"], I16),
    (&["leftValid"], Bool),
    (&["leftOn"], Bool),
    (&["leftRemainSec"], I16),
    (&["greenValid"], Bool),
    (&["greenOn"], Bool),
    (&["greenRemainSec"], I16),
    (&["rightValid"], Bool),
    (&["rightOn"], Bool),
    (&["rightRemainSec"], I16),
    (&["uturnValid"], Bool),
    (&["uturnOn"], Bool),
    (&["uturnRemainSec"], I16),
    (&["uiCounterValid"], Bool),
    (&["uiCounterRemainSec"], I16),
];

const NAVI_SPEED: Schema = &[
    (&["roadLimitValid"], Bool),
    (&["roadLimitKph"], I16),
    (&["sdiPresent"], Bool),
    (&["sdiType"], I32),
    (&["sdiDistanceM"], I32),
    (&["sdiSpeedLimitKph"], I16),
    (&["sdiSectionType"], I32),
    (&["sdiBlockType"], I32),
    (&["sdiBlockSpeedKph"], I16),
    (&["sdiBlockDistanceM"], I32),
    (&["secondarySdiPresent"], Bool),
    (&["secondarySdiType"], I32),
    (&["secondarySdiDistanceM"], I32),
    (&["secondarySdiSpeedLimitKph"], I16),
    (&["secondarySdiSectionType"], I32),
    (&["secondarySdiBlockType"], I32),
    (&["secondarySdiBlockSpeedKph"], I16),
    (&["secondarySdiBlockDistanceM"], I32),
    (&["sectionPresent"], Bool),
    (&["sectionActive"], Bool),
    (&["sectionSpeedLimitKph"], I16),
    (&["sectionAverageKph"], F32),
    (&["sectionOverallAverageKph"], F32),
    (&["sectionRemainingDistanceM"], F32),
    (&["sectionRemainingTimeSec"], I32),
    (&["sectionProgress"], F32),
    (&["sectionSuspended"], Bool),
    (&["sectionOffRoute"], Bool),
];

const NAVI_STATUS: Schema = &[
    (&["guidanceActive"], Bool),
    (&["offRoute"], Bool),
    (&["routePresent"], Bool),
];

const NAVI_VEHICLE: Schema = &[
    (&["meta", "present"], Bool),
    (&["latitude"], F64),
    (&["longitude"], F64),
    (&["headingDeg"], F32),
    (&["speedKph"], F32),
    (&["roadName"], Text),
];

const OBD_TIRE: Schema = &[(&["pressurePsi"], F32), (&["temperatureC"], F32)];

const RADAR_LEAD: Schema = &[
    (&["dRel"], F32),
    (&["yRel"], F32),
    (&["vRel"], F32),
    (&["aRel"], F32),
    (&["vLead"], F32),
    (&["aLead"], F32),
    (&["dPath"], F32),
    (&["vLat"], F32),
    (&["vLeadK"], F32),
    (&["aLeadK"], F32),
    (&["fcw"], Bool),
    (&["status"], Bool),
    (&["aLeadTau"], F32),
    (&["modelProb"], F32),
    (&["radar"], Bool),
    (&["radarTrackId"], I32),
    (&["jLead"], F32),
    (&["score"], F32),
];

const RADAR_POINT: Schema = &[
    (&["trackId"], U32),
    (&["dRel"], F32),
    (&["yRel"], F32),
    (&["vRel"], F32),
    (&["measured"], Bool),
    (
        &["radarSource"],
        Enum(&["frontRadar", "scc", "corner235", "corner180", "corner430"]),
    ),
];

const TPMS: Schema = &[
    (&["fl"], F32),
    (&["fr"], F32),
    (&["rl"], F32),
    (&["rr"], F32),
];

const XYZ_MEASUREMENT: Schema = &[
    (&["x"], F32),
    (&["y"], F32),
    (&["z"], F32),
    (&["xStd"], F32),
    (&["yStd"], F32),
    (&["zStd"], F32),
    (&["valid"], Bool),
];

const XYZ: Schema = &[(&["x"], UnsignedCm), (&["y"], Mm), (&["z"], Mm)];

const ACTUATORS: Schema = &[
    (&["steeringAngleDeg"], F32),
    (&["accel"], F32),
    (&["curvature"], F32),
];

pub(crate) const CAR_STATE: Schema = &[
    (&["vEgo"], F32),
    (&["aEgo"], F32),
    (&["vEgoCluster"], F32),
    (&["vCruiseCluster"], F32),
    (&["steeringAngleDeg"], F32),
    (&["brakeHoldActive"], Bool),
    (&["softHoldActive"], I16),
    (&["carrotCruise"], I16),
    (&["gearStep"], I16),
    (&["useLaneLineSpeed"], F32),
    (&["brakeLights"], Bool),
    (&["leftBlindspot"], Bool),
    (&["rightBlindspot"], Bool),
    (&["leftLaneLine"], I16),
    (&["rightLaneLine"], I16),
    (
        &["gearShifter"],
        Enum(&[
            "unknown",
            "park",
            "drive",
            "neutral",
            "reverse",
            "sport",
            "low",
            "brake",
            "eco",
            "manumatic",
        ]),
    ),
    (&["leftBlinker"], Bool),
    (&["rightBlinker"], Bool),
    (&["fuelGauge"], F32),
    (&["ureaGauge"], F32),
    (&["tpms"], Struct(TPMS)),
    (&["evModeValid"], Bool),
    (&["evModeActive"], Bool),
];

pub(crate) const CONTROLS_STATE: Schema = &[
    (&["deprecated", "enabled"], Bool),
    (&["deprecated", "vCruiseCluster"], F32),
    (&["activeLaneLine"], Bool),
    (&["curvature"], F32),
    (&["desiredCurvature"], F32),
    (
        &["lateralControlState", "torqueState", "actualLateralAccel"],
        F32,
    ),
    (
        &["lateralControlState", "torqueState", "desiredLateralAccel"],
        F32,
    ),
    (&["lateralControlState", "torqueState", "output"], F32),
];

pub(crate) const DEVICE_STATE: Schema = &[
    (&["memoryUsagePercent"], I8),
    (&["freeSpacePercent"], F32),
    (&["cpuTempC"], F32s),
    (
        &["deviceType"],
        Enum(&[
            "unknown",
            "neo",
            "chffrAndroid",
            "chffrIos",
            "tici",
            "pc",
            "tizi",
            "mici",
        ]),
    ),
    (&["started"], Bool),
];

pub(crate) const PERIPHERAL_STATE: Schema = &[(&["voltage"], U32)];

pub(crate) const CARROT_MAN: Schema = &[
    (&["activeCarrot"], I32),
    (&["nRoadLimitSpeed"], I32),
    (&["xSpdType"], I32),
    (&["xSpdLimit"], I32),
    (&["xSpdDist"], I32),
    (&["xSpdCountDown"], I32),
    (&["xTurnInfo"], I32),
    (&["xDistToTurn"], I32),
    (&["xTurnCountDown"], I32),
    (&["atcType"], Text),
    (&["szPosRoadName"], Text),
    (&["szTBTMainText"], Text),
    (&["desiredSpeed"], I32),
    (&["xPosLat"], F32),
    (&["xPosLon"], F32),
    (&["xPosAngle"], F32),
    (&["xPosSpeed"], F32),
    (&["trafficState"], I32),
    (&["nGoPosDist"], I32),
    (&["nGoPosTime"], I32),
    (&["szSdiDescr"], Text),
    (&["naviPaths"], Text),
    (&["desiredSource"], Text),
    (&["vehicleNaviActive"], Bool),
    (&["vehicleNaviSpeed"], I32),
    (&["vehicleNaviSectionActive"], Bool),
    (&["vehicleNaviAvailable"], Bool),
    (&["vehicleNaviCurveCurrentSpeed"], F32),
    (&["vehicleNaviCurveIsRamp"], Bool),
    (&["vehicleNaviJunctionType"], U8),
    (&["vehicleNaviJunctionSide"], U8),
    (&["vehicleNaviJunctionDistance"], I32),
];

pub(crate) const SELFDRIVE_STATE: Schema = &[
    (&["enabled"], Bool),
    (
        &["personality"],
        Enum(&["aggressive", "standard", "relaxed", "moreRelaxed"]),
    ),
    (
        &["alertStatus"],
        Enum(&["normal", "userPrompt", "critical"]),
    ),
    (&["alertSize"], Enum(&["none", "small", "mid", "full"])),
    (&["alertType"], Text),
    (&["alertText1"], Text),
    (&["alertText2"], Text),
];

pub(crate) const GPS_LOCATION_EXTERNAL: Schema = &[
    (&["latitude"], F64),
    (&["longitude"], F64),
    (&["speed"], F32),
    (&["bearingDeg"], F32),
    (&["bearingAccuracyDeg"], F32),
    (&["speedAccuracy"], F32),
    (&["hasFix"], Bool),
    (&["altitude"], F64),
    (&["horizontalAccuracy"], F32),
    (&["verticalAccuracy"], F32),
    (&["unixTimestampMillis"], F64),
];

pub(crate) const LONGITUDINAL_PLAN: Schema = &[
    (&["accels"], FirstF32),
    (&["speeds"], FirstF32),
    (&["jerks"], FirstF32),
    (&["tFollow"], F32),
    (&["desiredDistance"], F32),
    (&["myDrivingMode"], I32),
    (&["xState"], I32),
    (&["trafficState"], I32),
    (
        &["longitudinalPlanSource"],
        Enum(&["cruise", "lead0", "lead1", "lead2", "e2e"]),
    ),
    (&["cruiseTarget"], F32),
];

pub(crate) const MODEL_V2: Schema = &[
    (&["frameId"], U32),
    (&["frameIdExtra"], U32),
    (&["position"], Struct(XYZ)),
    (&["velocity"], Struct(MODEL_VELOCITY)),
    (&["laneLines"], Structs(XYZ)),
    (&["laneLineProbs"], F32s),
    (&["roadEdges"], Structs(XYZ)),
    (&["roadEdgeStds"], F32s),
    (&["leadsV3"], Structs(MODEL_LEAD)),
    (&["laneLineStds"], F32s),
    (&["frameAge"], I32),
    (&["frameDropPerc"], F32),
    (&["modelExecutionTime"], F32),
];

pub(crate) const LIVE_CALIBRATION: Schema = &[
    (
        &["calStatus"],
        Enum(&["uncalibrated", "calibrated", "invalid", "recalibrating"]),
    ),
    (&["calCycle"], I32),
    (&["calPerc"], I8),
    (&["validBlocks"], I32),
    (&["rpyCalib"], F32s),
    (&["height"], F32s),
];

pub(crate) const ROAD_CAMERA_STATE: Schema = &[
    (&["frameId"], U32),
    (
        &["sensor"],
        Enum(&["unknown", "ar0231", "ox03c10", "os04c10"]),
    ),
    (&["timestampEof"], U64),
];

pub(crate) const LATERAL_PLAN: Schema = &[
    (&["useLaneLines"], Bool),
    (&["latDebugText"], Text),
    (&["position"], Struct(XYZ)),
    (&["distances"], F32s),
    (
        &["laneChangeState"],
        Enum(&[
            "off",
            "preLaneChange",
            "laneChangeStarting",
            "laneChangeFinishing",
        ]),
    ),
    (&["laneChangeDirection"], Enum(&["none", "left", "right"])),
];

pub(crate) const RADAR_STATE: Schema = &[
    (&["leadOne"], Struct(RADAR_LEAD)),
    (&["leadTwo"], Struct(RADAR_LEAD)),
    (&["leadRight"], Struct(RADAR_LEAD)),
    (&["leadLeft"], Struct(RADAR_LEAD)),
    (&["leadsLeft"], Structs(RADAR_LEAD)),
    (&["leadsCenter"], Structs(RADAR_LEAD)),
    (&["leadsRight"], Structs(RADAR_LEAD)),
    (&["leadsLeft2"], Structs(RADAR_LEAD)),
    (&["leadsRight2"], Structs(RADAR_LEAD)),
    (&["leadsCutIn"], Structs(RADAR_LEAD)),
];

pub(crate) const CAR_CONTROL: Schema = &[
    (&["latActive"], Bool),
    (&["longActive"], Bool),
    (&["actuators"], Struct(ACTUATORS)),
];

pub(crate) const LIVE_DELAY: Schema = &[(&["lateralDelay"], F32), (&["calPerc"], I8)];

pub(crate) const LIVE_TORQUE_PARAMETERS: Schema = &[
    (&["liveValid"], Bool),
    (&["latAccelFactorFiltered"], F32),
    (&["frictionCoefficientFiltered"], F32),
    (&["calPerc"], I8),
];

pub(crate) const LIVE_PARAMETERS: Schema = &[(&["angleOffsetDeg"], F32), (&["steerRatio"], F32)];

pub(crate) const LIVE_TRACKS: Schema = &[(&["points"], Structs(RADAR_POINT))];

pub(crate) const CAMERA_ODOMETRY: Schema = &[
    (&["frameId"], U32),
    (&["timestampEof"], U64),
    (&["trans"], F32s),
    (&["rot"], F32s),
    (&["transStd"], F32s),
    (&["rotStd"], F32s),
];

pub(crate) const CARROT_NAVI: Schema = &[
    (&["schemaVersion"], U16),
    (&["generation"], U64),
    (&["sessionId"], Text),
    (&["publishMonoTimeNanos"], U64),
    (&["connected"], Bool),
    (&["vehicle"], Struct(NAVI_VEHICLE)),
    (&["guidanceCurrent"], Struct(NAVI_GUIDANCE)),
    (&["guidanceNext"], Struct(NAVI_GUIDANCE)),
    (&["laneCurrent"], Struct(NAVI_LANE)),
    (&["laneAhead"], Structs(NAVI_LANE)),
    (&["speed"], Struct(NAVI_SPEED)),
    (&["trafficSignal"], Struct(NAVI_SIGNAL)),
    (&["crossroad"], Struct(NAVI_CROSSROAD)),
    (&["route"], Struct(NAVI_ROUTE)),
    (&["navigationStatus"], Struct(NAVI_STATUS)),
];

pub(crate) const LIVE_POSE: Schema = &[
    (&["orientationNED"], Struct(XYZ_MEASUREMENT)),
    (&["velocityDevice"], Struct(XYZ_MEASUREMENT)),
    (&["accelerationDevice"], Struct(XYZ_MEASUREMENT)),
    (&["angularVelocityDevice"], Struct(XYZ_MEASUREMENT)),
    (&["inputsOK"], Bool),
    (&["posenetOK"], Bool),
    (&["sensorsOK"], Bool),
    (&["timestamp"], U64),
];

pub(crate) const OBD_DATA: Schema = &[
    (&["connected"], Bool),
    (&["tires"], Structs(OBD_TIRE)),
    (&["battTempMax"], Text),
    (&["packVoltage"], Text),
    (&["packPower"], Text),
    (&["availDischargePower"], Text),
    (&["availChargePower"], Text),
];
