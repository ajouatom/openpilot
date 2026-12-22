//! Only the isolated collector links these readers. The callback borrows the
//! media payload from the bounded queue buffer until the next poll.
use std::time::Duration;

use capnp::dynamic_value::Reader;
use serde::ser::{Error, Serialize, SerializeMap, SerializeSeq, Serializer};

use crate::decode::read_bounded_frame;
use crate::log_capnp::event;
use crate::native::Queue;
use crate::{DecodeError, MAX_FRAME_BYTES, MAX_NAVI_IMAGE_BYTES, MAX_NAVI_MEDIA_BYTES, ReadError};

// Leave room for the segment table, Event and text surrounding a full payload.
const NAVI_FRAME_BYTES: usize = MAX_NAVI_MEDIA_BYTES + 4096;
const STALE_NS: u64 = 3_000_000_000;

#[derive(Clone, Copy)]
pub enum NaviService {
    State,
    Media,
}

pub struct NaviSubscription {
    service: NaviService,
    queue: Queue,
}

impl NaviSubscription {
    /// As for Subscription::attach, require an isolated Linux PC test namespace
    /// and a supervisor that ignores SIGUSR2 before launching the collector.
    pub fn attach(service: NaviService) -> Result<Self, ReadError> {
        let name = match service {
            NaviService::State => c"carrotNavi",
            NaviService::Media => c"carrotNaviMedia",
        };
        Ok(Self {
            service,
            queue: Queue::attach(
                name,
                match service {
                    NaviService::State => MAX_FRAME_BYTES,
                    NaviService::Media => NAVI_FRAME_BYTES,
                },
            )?,
        })
    }

    /// None means the queue is empty. Invalid or unrelated records are consumed
    /// and reported as Decode errors so the next media unit can still be read.
    pub fn poll<T>(
        &mut self,
        receive: impl FnOnce(NaviMetadata<'_>, &[u8]) -> T,
    ) -> Result<Option<T>, ReadError> {
        let frame = self.queue.read(Duration::ZERO)?;
        frame
            .bytes
            .map(|bytes| {
                project(self.service, bytes, frame.received_ns, receive).map_err(ReadError::Decode)
            })
            .transpose()
    }
}

// Use schema names directly for the entire CarrotNaviState subtree, including
// nested item metadata and coordinates. Only this typed union member can reach
// the visitor. Never visit Data, capabilities, or arbitrary Event fields.
struct StateValue<'a>(Reader<'a>);

impl Serialize for StateValue<'_> {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        match self.0 {
            Reader::Bool(v) => serializer.serialize_bool(v),
            Reader::Int16(v) => serializer.serialize_i16(v),
            Reader::Int32(v) => serializer.serialize_i32(v),
            Reader::UInt16(v) => serializer.serialize_u16(v),
            Reader::UInt64(v) => serializer.serialize_u64(v),
            Reader::Float32(v) if v.is_finite() => serializer.serialize_f64(v.into()),
            Reader::Float64(v) if v.is_finite() => serializer.serialize_f64(v),
            Reader::Text(v) => serializer.serialize_str(v.to_str().map_err(S::Error::custom)?),
            Reader::Struct(v) => {
                let fields = v.get_schema().get_fields().map_err(S::Error::custom)?;
                let mut map = serializer.serialize_map(None)?;
                for field in fields {
                    // pycapnp to_dict() omits absent pointer fields.
                    if !v.has(field).map_err(S::Error::custom)? {
                        continue;
                    }
                    let name = field.get_proto().get_name().map_err(S::Error::custom)?;
                    let value = v.get(field).map_err(S::Error::custom)?;
                    map.serialize_entry(
                        name.to_str().map_err(S::Error::custom)?,
                        &StateValue(value),
                    )?;
                }
                map.end()
            }
            Reader::List(v) => {
                // The largest list published by carrot_navi_cereal is route.polyline.
                if v.len() > 256 {
                    return Err(S::Error::custom("oversized navigation list"));
                }
                let mut list = serializer.serialize_seq(Some(v.len() as usize))?;
                for item in v.iter() {
                    list.serialize_element(&StateValue(item.map_err(S::Error::custom)?))?;
                }
                list.end()
            }
            _ => Err(S::Error::custom("unsupported navigation value")),
        }
    }
}

#[derive(serde::Serialize)]
pub struct NaviMetadata<'a>(Metadata<'a>);

#[derive(serde::Serialize)]
#[serde(tag = "type", rename_all_fields = "camelCase")]
enum Metadata<'a> {
    #[serde(rename = "carrotNaviState")]
    State {
        version: u8,
        log_mono_time: u64,
        state: StateValue<'a>,
    },
    #[serde(rename = "carrotNaviMedia")]
    Media {
        version: u8,
        log_mono_time: u64,
        session_id: &'a str,
        kind: &'static str,
        name: &'a str,
        sequence: u64,
        source_timestamp_millis: u64,
        received_mono_time_nanos: u64,
        present: bool,
        message_type: u8,
        format_or_reason: u8,
        flags: u16,
        width: u16,
        height: u16,
        reason: &'a str,
        bootstrap: bool,
    },
}

fn text(value: capnp::text::Reader<'_>) -> Result<&str, DecodeError> {
    value.to_str().map_err(|_| DecodeError::Malformed)
}

fn project<T>(
    service: NaviService,
    bytes: &[u8],
    received_ns: u64,
    receive: impl FnOnce(NaviMetadata<'_>, &[u8]) -> T,
) -> Result<T, DecodeError> {
    let message = read_bounded_frame(bytes, NAVI_FRAME_BYTES)?;
    let root = message.get_root::<event::Reader>()?;
    let log_mono_time = root.get_log_mono_time();
    if !root.get_valid()
        || log_mono_time == 0
        || log_mono_time > received_ns
        || received_ns - log_mono_time > STALE_NS
    {
        return Err(DecodeError::Malformed);
    }
    root.total_size()?;
    let value = root.which().map_err(|_| DecodeError::SchemaMismatch)?;
    let (metadata, payload) = match (service, value) {
        (NaviService::State, event::CarrotNavi(data)) if root.has_carrot_navi() => (
            Metadata::State {
                version: 1,
                log_mono_time,
                state: StateValue(data?.into()),
            },
            &[][..],
        ),
        (NaviService::Media, event::CarrotNaviMedia(data)) => {
            let data = data?;
            let name = text(data.get_name()?)?;
            let (kind, bootstrap) = match text(data.get_kind()?)? {
                "render" if name == "map_main" => ("render", false),
                "web_render" if name == "map_main" => ("render", true),
                "image" => ("image", false),
                "web_image" => ("image", true),
                _ => return Err(DecodeError::WrongService),
            };
            let payload = data.get_payload()?;
            if payload.len() > MAX_NAVI_MEDIA_BYTES
                || (kind == "image" && payload.len() > MAX_NAVI_IMAGE_BYTES)
            {
                return Err(DecodeError::TooLarge);
            }
            (
                Metadata::Media {
                    version: 1,
                    log_mono_time,
                    session_id: text(data.get_session_id()?)?,
                    kind,
                    name,
                    sequence: data.get_sequence(),
                    source_timestamp_millis: data.get_source_timestamp_millis(),
                    received_mono_time_nanos: data.get_received_mono_time_nanos(),
                    present: data.get_present(),
                    message_type: data.get_message_type(),
                    format_or_reason: data.get_format_or_reason(),
                    flags: data.get_flags(),
                    width: data.get_width(),
                    height: data.get_height(),
                    reason: text(data.get_reason()?)?,
                    bootstrap,
                },
                payload,
            )
        }
        _ => return Err(DecodeError::WrongService),
    };
    Ok(receive(NaviMetadata(metadata), payload))
}

#[cfg(test)]
mod tests {
    use super::*;
    use capnp::{message::Builder, serialize::write_message_to_words};

    const TIME: u64 = 5_000_000_000;

    #[test]
    fn preserves_nested_state_and_rejects_stale_or_unrelated_events() {
        let mut message = Builder::new_default();
        let mut root = message.init_root::<event::Builder>();
        root.set_valid(true);
        root.set_log_mono_time(TIME);
        let mut state = root.init_carrot_navi();
        state.set_generation(u64::MAX);
        state.reborrow().init_vehicle().set_road_name("강변북로");
        let mut lane = state.reborrow().init_lane_ahead(1).get(0);
        lane.reborrow().init_meta().set_sequence(7);
        lane.set_turn_info(&[-1, 2][..]).unwrap();
        state
            .init_route()
            .init_polyline(1)
            .get(0)
            .set_latitude(37.5);
        let bytes = write_message_to_words(&message);
        let json = project(NaviService::State, &bytes, TIME, |metadata, payload| {
            assert!(payload.is_empty());
            serde_json::to_value(metadata).unwrap()
        })
        .unwrap();
        assert_eq!(json["type"], "carrotNaviState");
        assert_eq!(json["logMonoTime"], TIME);
        let state = &json["state"];
        assert_eq!(state["generation"], u64::MAX);
        assert_eq!(state["vehicle"]["roadName"], "강변북로");
        assert_eq!(state["laneAhead"][0]["meta"]["sequence"], 7);
        assert_eq!(state["laneAhead"][0]["turnInfo"][0], -1);
        assert_eq!(state["route"]["polyline"][0]["latitude"], 37.5);
        for now in [TIME - 1, TIME + STALE_NS + 1] {
            assert!(project(NaviService::State, &bytes, now, |_, _| ()).is_err());
        }
        assert!(project(NaviService::Media, &bytes, TIME, |_, _| ()).is_err());
    }

    #[test]
    fn filters_map_names_and_keeps_bootstrap_payload_binary() {
        for (kind, name, expected, size) in [
            ("render", "other", None, 10),
            (
                "web_render",
                "map_main",
                Some("render"),
                MAX_NAVI_MEDIA_BYTES,
            ),
            ("web_image", "turn", Some("image"), 8),
            ("image", "turn", Some("image"), 0),
            ("image", "turn", Some("image"), MAX_NAVI_IMAGE_BYTES),
            ("image", "turn", None, MAX_NAVI_IMAGE_BYTES + 1),
        ] {
            let mut message = Builder::new_default();
            let mut root = message.init_root::<event::Builder>();
            root.set_valid(true);
            root.set_log_mono_time(TIME);
            let mut media = root.init_carrot_navi_media();
            media.set_name(name);
            media.set_kind(kind);
            media.set_source_timestamp_millis(123);
            let payload = vec![0xff; size];
            media.set_payload(&payload);
            let bytes = write_message_to_words(&message);
            let projected = project(NaviService::Media, &bytes, TIME, |metadata, data| {
                assert_eq!(data, payload);
                let json = serde_json::to_value(metadata).unwrap();
                assert_eq!(json["type"], "carrotNaviMedia");
                assert_eq!(json["sourceTimestampMillis"], 123);
                assert_eq!(json["kind"], expected.unwrap());
                assert_eq!(json["bootstrap"], kind.starts_with("web_"));
                assert!(json.get("payload").is_none());
            });
            assert_eq!(projected.is_ok(), expected.is_some());
        }
    }
}
