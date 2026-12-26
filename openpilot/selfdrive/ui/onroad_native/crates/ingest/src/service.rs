//! 받는 메시지의 목록. 구독도 해석도 이 표 하나를 따른다.

const SMALL: usize = 250 * 1024;
const MEDIUM: usize = 2 * 1024 * 1024;
const BIG: usize = 10 * 1024 * 1024;

macro_rules! services {
    ($($service:ident $name:literal $hz:literal $queue:ident;)*) => {
        /// 화면이 쓰는 openpilot 서비스.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Service { $($service),* }

        impl Service {
            /// 구독하는 것 전부.
            pub const ALL: &[Service] = &[$(Service::$service),*];

            /// msgq 이름.
            pub const fn name(self) -> &'static str {
                match self { $(Service::$service => $name),* }
            }

            /// 보내는 주기(Hz). 0 이면 일이 있을 때만 보낸다.
            pub const fn hz(self) -> f32 {
                match self { $(Service::$service => $hz),* }
            }

            /// 공유 메모리 크기. 보내는 쪽(`cereal/services.py`)과 같아야 한다.
            pub const fn queue_bytes(self) -> usize {
                match self { $(Service::$service => $queue),* }
            }
        }
    };
}

services! {
    ModelV2 "modelV2" 20.0 BIG;
    CarState "carState" 100.0 SMALL;
    CarControl "carControl" 100.0 SMALL;
    CarOutput "carOutput" 100.0 SMALL;
    CarParams "carParams" 0.02 SMALL;
    ControlsState "controlsState" 100.0 MEDIUM;
    SelfdriveState "selfdriveState" 100.0 SMALL;
    LongitudinalPlan "longitudinalPlan" 20.0 SMALL;
    LateralPlan "lateralPlan" 20.0 SMALL;
    LiveParameters "liveParameters" 20.0 SMALL;
    LiveCalibration "liveCalibration" 4.0 SMALL;
    LivePose "livePose" 20.0 SMALL;
    RadarState "radarState" 20.0 SMALL;
    LiveTracks "liveTracks" 20.0 SMALL;
    CarrotMan "carrotMan" 0.0 SMALL;
    CarrotNavi "carrotNavi" 2.0 SMALL;
    DriverMonitoringState "driverMonitoringState" 20.0 SMALL;
    DriverStateV2 "driverStateV2" 20.0 SMALL;
    RoadCameraState "roadCameraState" 20.0 SMALL;
    WideRoadCameraState "wideRoadCameraState" 20.0 SMALL;
    DeviceState "deviceState" 2.0 SMALL;
    PandaStates "pandaStates" 10.0 SMALL;
    PeripheralState "peripheralState" 2.0 SMALL;
    GpsLocationExternal "gpsLocationExternal" 10.0 SMALL;
    ObdData "obdData" 1.0 SMALL;
    VisionResult "customReservedRawData0" 0.0 SMALL;
    BlindspotSources "customReservedRawData1" 0.0 SMALL;
}

/// 서비스 묶음.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ServiceSet(u32);

impl ServiceSet {
    pub const fn of(services: &[Service]) -> Self {
        let mut bits = 0;
        let mut i = 0;
        while i < services.len() {
            bits |= 1 << services[i] as u32;
            i += 1;
        }
        Self(bits)
    }

    pub fn insert(&mut self, service: Service) {
        self.0 |= 1 << service as u32;
    }

    pub const fn touches(self, other: ServiceSet) -> bool {
        self.0 & other.0 != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 보내는 쪽 표가 바뀌면 큐 크기가 어긋나 메시지를 못 받는다.
    #[test]
    fn matches_the_senders_table() {
        let table = include_str!("../../../../../../cereal/services.py");
        for service in Service::ALL {
            let head = format!("\"{}\": (", service.name());
            let row = table.lines().find_map(|line| line.trim().strip_prefix(&head)).expect(&head);
            let hz: f32 = row.split(',').nth(1).unwrap().trim().trim_end_matches([')', '.']).parse().unwrap();
            let queue = match row {
                row if row.contains("QueueSize.BIG") => BIG,
                row if row.contains("QueueSize.MEDIUM") => MEDIUM,
                _ => SMALL,
            };
            assert_eq!((service.hz(), service.queue_bytes()), (hz, queue), "{}", service.name());
        }
    }
}
