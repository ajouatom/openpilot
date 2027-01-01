//! Exact masks from `opendbc/car/hyundai/values.py` (original MIT provenance).
pub const HDA2: u32 = 1;
pub const ALT_BUTTONS: u32 = 1 << 1;
pub const ALT_GEARS: u32 = 1 << 2;
pub const CAMERA_SCC: u32 = 1 << 3;
pub const ALT_LIMITS: u32 = 1 << 4;
pub const ENABLE_BLINKERS: u32 = 1 << 5;
pub const ALT_GEARS_2: u32 = 1 << 6;
pub const SEND_LFA: u32 = 1 << 7;
pub const USE_FCA: u32 = 1 << 8;
pub const ALT_STEERING: u32 = 1 << 9;
pub const HYBRID: u32 = 1 << 10;
pub const EV: u32 = 1 << 11;
pub const MANDO_RADAR: u32 = 1 << 12;
pub const CANFD: u32 = 1 << 13;
pub const RADAR_SCC: u32 = 1 << 14;
pub const CHECKSUM_CRC8: u32 = 1 << 16;
pub const CHECKSUM_6B: u32 = 1 << 17;
pub const LEGACY: u32 = 1 << 18;
pub const UNSUPPORTED_LONGITUDINAL: u32 = 1 << 19;
pub const CANFD_NO_RADAR_DISABLE: u32 = 1 << 20;
pub const CLUSTER_GEARS: u32 = 1 << 21;
pub const TCU_GEARS: u32 = 1 << 22;
pub const MIN_STEER_32_MPH: u32 = 1 << 23;
pub const ANGLE_CONTROL: u32 = 1 << 24;
pub const FCEV: u32 = 1 << 25;
pub const ALT_LIMITS_2: u32 = 1 << 26;
pub const CLUSTER_DIRECT_TX: u32 = 1 << 27;
pub const CANFD_SPAS_BLINKERS: u32 = 1 << 28;
pub const PEDAL_INTERCEPTOR: u32 = 1 << 29;
pub const CC_ONLY_CAR: u32 = 1 << 31;

pub mod ext {
    /// `NaviLimitDisplay`: classic CAN, 4-byte LFAHDA_MFC, camera SCC11 and Navi_HU.
    pub const NAVI_LIMIT_DISPLAY: u32 = 1 << 1;
    pub const NAVI_CLUSTER: u32 = 1 << 2;
    pub const HAS_LFAHDA: u32 = 1 << 4;
    pub const GEARS_NONE: u32 = 1 << 6;
    pub const RADAR_GROUP1: u32 = 1 << 7;
    pub const GEARS_69: u32 = 1 << 10;
    pub const RADAR_GROUP3: u32 = 1 << 11;
    pub const CORNER_235: u32 = 1 << 12;
    pub const CORNER_180: u32 = 1 << 13;
    pub const CORNER_430: u32 = 1 << 14;
    pub const RADAR_GROUP4: u32 = 1 << 15;
    pub const EV_MODE_230: u32 = 1 << 16;
    pub const BOSCH_RADAR: u32 = 1 << 17;
    pub const BOSCH_RADAR_BUS1: u32 = 1 << 18;
    /// The camera's ADRV_0x1EA is DLC 32: an external indicator hold can be
    /// carried in it (carrot 6af3073e3).
    pub const CANFD_INDICATOR_HOLD: u32 = 1 << 19;
    /// `CanfdBlinkerKickNoLever`: the Kick runs on a car with stock SPAS but
    /// no 0x3C1 lever message; drivingd must not treat it as a verified-lever
    /// Kick car (it isolates the lamp through the ownership journal instead).
    pub const KICK_NO_LEVER: u32 = 1 << 20;
    /// `CanfdBlinkerKickNoStock`: the Kick runs on a car with no stock SPAS
    /// sender (no APRK); always together with `KICK_NO_LEVER`.
    pub const KICK_NO_STOCK: u32 = 1 << 21;
    /// carrot 9f212fae5 `CANFD_ALT_BLINKER_STALKS` (2**20 there, taken here by
    /// `KICK_NO_LEVER`): the ECAN 0x417/DLC8 lever is used instead of 0x3C1.
    pub const CANFD_ALT_BLINKER_STALKS: u32 = 1 << 22;
}

pub mod safety {
    pub const EV_GAS: u16 = 1;
    pub const HYBRID_GAS: u16 = 2;
    pub const LONG: u16 = 4;
    pub const CAMERA_SCC: u16 = 8;
    pub const LKA_STEERING: u16 = 16;
    pub const ALT_BUTTONS: u16 = 32;
    pub const ALT_LIMITS: u16 = 64;
    pub const ALT_STEERING: u16 = 128;
    pub const FCEV_GAS: u16 = 256;
    pub const ALT_LIMITS_2: u16 = 512;
    pub const CLUSTER_DIRECT_TX: u16 = 2048;
    pub const CANFD_SPAS_BLINKERS: u16 = 4096;
    pub const PEDAL_INTERCEPTOR: u16 = 8192;
    /// `VirtualShiftTest` on a CAN-FD car: while we ask for it, panda sends every
    /// 0x1CF with a regen paddle again at once, without the paddle. It takes the car's
    /// warning about a paddle (0x2B5) back the same way, asked or not. On a classic-CAN
    /// car the same bit is `PEDAL_INTERCEPTOR`.
    pub const CANFD_HIDE_PADDLES: u16 = 8192;
    pub const PEDAL_INTERCEPTOR_RAY: u16 = 16384;
    /// Observed SPAS + stalk contract on the camera-SCC harness: panda
    /// admits the Kick ids behind stock SPAS frames.
    pub const CANFD_BLINKER_KICK: u16 = 32768;
    /// `ClassicCgwBlinker` on a classic-CAN car (hyundai / hyundaiLegacy
    /// models only): panda admits our CGW1 (0x541) right behind the stock
    /// one. On a CAN-FD car the same bit is `CANFD_SPAS_DIRECT`.
    pub const CLASSIC_CGW_BLINKER: u16 = 1024;
    /// carrot `CLU11_CRUISE_BUTTONS` (1024 there, taken here by `CLASSIC_CGW_BLINKER`) on a
    /// classic-CAN car: the cruise buttons are on CLU11 although 0x3EF is on the bus. On a
    /// CAN-FD car the same bit is `CLUSTER_DIRECT_TX`.
    pub const CLU11_CRUISE_BUTTONS: u16 = 2048;
    /// joongyu01/carrot-wip-dev `CANFD_SPAS_DIRECT` on a CAN-FD Kick car
    /// (`CanfdBlinkerKickMode` 2/3): panda queues our SPAS frames as they
    /// come instead of holding each for the next stock frame. Only the
    /// hyundaiCanfd model reads it, and only next to `CANFD_BLINKER_KICK`.
    pub const CANFD_SPAS_DIRECT: u16 = 1024;
}
