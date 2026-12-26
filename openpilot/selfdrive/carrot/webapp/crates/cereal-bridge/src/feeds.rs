//! What another program on the network may read from the car through the web.
//!
//! The first group is what the earlier web offered. Its names, wire formats and
//! rates stay as they are. No cabin picture, sound, car identity, account or process
//! list is ever added here.
use crate::{
    compact::{self, Schema, schema::*},
    json,
    log_capnp::event,
};
use capnp::{
    message::{Reader, ReaderOptions, ReaderSegments},
    serialize::read_message_from_flat_slice,
};
use std::time::Duration;

pub struct Feed {
    pub name: &'static str,
    /// The newest event at this pace. A faster publisher loses the ones between.
    interval_ms: u16,
    compact: Option<(u8, Schema)>,
}

const fn compact(name: &'static str, interval_ms: u16, id: u8, schema: Schema) -> Feed {
    Feed {
        name,
        interval_ms,
        compact: Some((id, schema)),
    }
}

const fn raw(name: &'static str, interval_ms: u16) -> Feed {
    Feed {
        name,
        interval_ms,
        compact: None,
    }
}

/// A place in this list is one bit of a request, and names a frame to the server.
/// Both ends are always from one build.
pub const FEEDS: &[Feed] = &[
    compact("carState", 16, 1, CAR_STATE),
    compact("controlsState", 30, 2, CONTROLS_STATE),
    compact("deviceState", 500, 3, DEVICE_STATE),
    compact("peripheralState", 500, 4, PERIPHERAL_STATE),
    compact("carrotMan", 100, 5, CARROT_MAN),
    compact("selfdriveState", 200, 6, SELFDRIVE_STATE),
    compact("gpsLocationExternal", 500, 7, GPS_LOCATION_EXTERNAL),
    compact("longitudinalPlan", 50, 8, LONGITUDINAL_PLAN),
    compact("modelV2", 50, 9, MODEL_V2),
    compact("liveCalibration", 250, 10, LIVE_CALIBRATION),
    compact("roadCameraState", 250, 11, ROAD_CAMERA_STATE),
    compact("lateralPlan", 50, 12, LATERAL_PLAN),
    compact("radarState", 50, 13, RADAR_STATE),
    compact("carControl", 30, 14, CAR_CONTROL),
    compact("liveDelay", 250, 15, LIVE_DELAY),
    compact("liveTorqueParameters", 250, 16, LIVE_TORQUE_PARAMETERS),
    compact("liveParameters", 250, 17, LIVE_PARAMETERS),
    compact("liveTracks", 100, 18, LIVE_TRACKS),
    compact("cameraOdometry", 50, 19, CAMERA_ODOMETRY),
    compact("carrotNavi", 500, 21, CARROT_NAVI),
    compact("livePose", 50, 20, LIVE_POSE),
    compact("obdData", 50, 22, OBD_DATA),
    raw("navInstructionCarrot", 50),
    raw("wideRoadCameraState", 50),
    // Not in the earlier web.
    raw("accelerometer", 50),
    raw("gyroscope", 50),
    raw("gpsLocation", 500),
    raw("carOutput", 30),
    raw("onroadEvents", 100),
    raw("driverAssistance", 50),
    raw("driverMonitoringState", 50),
    raw("drivingModelData", 50),
    raw("navInstruction", 500),
    raw("navRoute", 500),
    raw("pandaStates", 100),
    raw("uiDebug", 50),
    // Pictures, for the camera address only.
    raw(ROAD[0], 10),
    raw(ROAD[1], 10),
];

/// The road camera as something else on the device already encodes it, the
/// preferred stream first.
pub const ROAD: [&str; 2] = ["livestreamRoadEncodeData", "roadEncodeData"];
/// A key picture is larger than any reading.
pub const MAX_FEED_BYTES: usize = 4 * 1024 * 1024;

/// Bounds what a damaged event can make a reader visit.
pub(crate) fn read(mut event: &[u8]) -> capnp::Result<Reader<impl ReaderSegments + '_>> {
    let options = ReaderOptions {
        traversal_limit_in_words: Some(MAX_FEED_BYTES),
        nesting_limit: 16,
    };
    read_message_from_flat_slice(&mut event, options)
}

const _: () = assert!(FEEDS.len() <= u64::BITS as usize);

impl Feed {
    /// The readings that a program may name, with their place in the list.
    pub fn readings() -> impl Iterator<Item = (usize, &'static Self)> {
        FEEDS
            .iter()
            .enumerate()
            .filter(|(_, feed)| !feed.pictures())
    }

    /// Every one counts, so none is skipped.
    pub fn pictures(&self) -> bool {
        ROAD.contains(&self.name)
    }

    pub fn has_compact(&self) -> bool {
        self.compact.is_some()
    }

    pub fn interval(&self) -> Duration {
        Duration::from_millis(self.interval_ms.into())
    }

    /// None if this feed has no compact form or the event cannot be read.
    pub fn compact(&self, event: &[u8], sequence: u16) -> Option<Vec<u8>> {
        let (id, schema) = self.compact?;
        compact::encode(self.name, id, schema, event, sequence)
    }

    /// None if the event cannot be read or its text would be too long.
    pub fn json(&self, event: &[u8]) -> Option<String> {
        json::encode(self.name, event)
    }
}

/// One encoded picture of a road camera event.
pub struct Picture {
    pub kind: String,
    pub frame_id: u32,
    pub encode_id: u32,
    pub segment_id: u32,
    pub flags: u32,
    pub width: u32,
    pub height: u32,
    pub header: Vec<u8>,
    pub data: Vec<u8>,
}

impl Picture {
    pub fn read(event: &[u8]) -> Option<Self> {
        let message = read(event).ok()?;
        let (event::LivestreamRoadEncodeData(frame) | event::RoadEncodeData(frame)) =
            message.get_root::<event::Reader>().ok()?.which().ok()?
        else {
            return None;
        };
        let frame = frame.ok()?;
        let index = frame.get_idx().ok()?;
        Some(Self {
            kind: compact::enumerant(Some(index.get_type().ok()?.into()))?,
            frame_id: index.get_frame_id(),
            encode_id: index.get_encode_id(),
            segment_id: index.get_segment_id(),
            flags: index.get_flags(),
            width: frame.get_width(),
            height: frame.get_height(),
            header: frame.get_header().ok()?.to_vec(),
            data: frame.get_data().ok()?.to_vec(),
        })
    }
}
