//! 외부 비전이 보내는 JSON 꾸러미. 필요한 값이 하나라도 어긋나면 꾸러미 전체를 버린다.

use model::Sides;
use serde_json::{Map, Value};

type Object = Map<String, Value>;

/// 차선을 마지막으로 언제 보았는지.
#[derive(Debug, Default)]
pub(crate) struct VisionResult {
    pub lane: Option<LaneSeen>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct LaneSeen {
    pub valid: bool,
    pub received_ns: u64,
}

impl VisionResult {
    pub fn read(&mut self, payload: &[u8]) {
        self.lane = parse(payload, "xiaogeVision").and_then(|data| lane_seen(&data));
    }
}

fn lane_seen(data: &Object) -> Option<LaneSeen> {
    let (lane, blindspot) = (data.get("lane")?.as_object()?, data.get("blindspot")?.as_object()?);
    blindspot.get("receivedMonoTimeNanos")?.as_u64()?;
    for side in ["left", "right", "valid"] {
        blindspot.get(side)?.as_bool()?;
    }
    for line in ["leftLine", "rightLine"] {
        lane.get(line)?.as_i64().filter(|kind| (-1..=1).contains(kind))?;
    }
    Some(LaneSeen {
        valid: lane.get("valid")?.as_bool()?,
        received_ns: lane.get("receivedMonoTimeNanos")?.as_u64()?,
    })
}

/// 옆 차를 차량 센서와 카메라 가운데 무엇이 잡았는지 나눠 적은 꾸러미.
#[derive(Debug, Default)]
pub(crate) struct BlindspotSources {
    pub packet: Option<BlindspotPacket>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BlindspotPacket {
    pub oem: Sides<bool>,
    pub vision: Sides<bool>,
    pub received_ns: u64,
}

impl BlindspotSources {
    pub fn read(&mut self, payload: &[u8]) {
        self.packet = parse(payload, "xiaogeBlindspotSources").and_then(|data| blindspot_packet(&data));
    }
}

fn blindspot_packet(data: &Object) -> Option<BlindspotPacket> {
    let both = |key| {
        let side = |name| data.get(name)?.as_object()?.get(key)?.as_bool();
        Some(Sides::new(side("left")?, side("right")?))
    };
    Some(BlindspotPacket {
        oem: both("oem")?,
        vision: both("vision")?,
        received_ns: data.get("receivedMonoTimeNanos")?.as_u64()?,
    })
}

fn parse(payload: &[u8], kind: &str) -> Option<Object> {
    let Value::Object(data) = serde_json::from_slice(payload).ok()? else { return None };
    let ours = data.get("type")?.as_str()? == kind && data.get("version")?.as_u64()? == 1;
    ours.then_some(data)
}
