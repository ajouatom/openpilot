//! `drm.h`와 `drm_mode.h`의 모양. 시험이 크기와 번호를 C 로 찍은 값과 비교한다.

use super::mode::Mode;

const fn request<T>(direction: u32, number: u32) -> u32 {
    direction << 30 | (size_of::<T>() as u32) << 16 | 0x64 << 8 | number
}

const WRITE: u32 = 1;
const BOTH: u32 = 3;

pub const GEM_CLOSE: u32 = request::<GemClose>(WRITE, 0x09);
pub const SET_CLIENT_CAP: u32 = request::<ClientCap>(WRITE, 0x0d);
pub const AUTH_MAGIC: u32 = request::<u32>(WRITE, 0x11);
pub const PRIME_HANDLE_TO_FD: u32 = request::<PrimeHandle>(BOTH, 0x2d);
pub const PRIME_FD_TO_HANDLE: u32 = request::<PrimeHandle>(BOTH, 0x2e);
pub const WAIT_VBLANK: u32 = request::<WaitVblank>(BOTH, 0x3a);
pub const GET_RESOURCES: u32 = request::<Resources>(BOTH, 0xa0);
pub const GET_CRTC: u32 = request::<Crtc>(BOTH, 0xa1);
pub const SET_CRTC: u32 = request::<Crtc>(BOTH, 0xa2);
pub const GET_CONNECTOR: u32 = request::<Connector>(BOTH, 0xa7);
pub const GET_PROPERTY: u32 = request::<Property>(BOTH, 0xaa);
pub const REMOVE_FB: u32 = request::<u32>(BOTH, 0xaf);
pub const PAGE_FLIP: u32 = request::<PageFlip>(BOTH, 0xb0);
pub const GET_PLANES: u32 = request::<Planes>(BOTH, 0xb5);
pub const GET_PLANE: u32 = request::<Plane>(BOTH, 0xb6);
pub const ADD_FB2: u32 = request::<AddFb2>(BOTH, 0xb8);
pub const GET_OBJECT_PROPERTIES: u32 = request::<ObjectProperties>(BOTH, 0xb9);
pub const ATOMIC: u32 = request::<Atomic>(BOTH, 0xbc);

pub const CLIENT_CAP_ATOMIC: u64 = 3;
pub const CONNECTED: u32 = 1;
pub const OBJECT_PLANE: u32 = 0xeeee_eeee;
pub const ATOMIC_TEST_ONLY: u32 = 0x100;
pub const ATOMIC_NONBLOCK: u32 = 0x200;
pub const VBLANK_ABSOLUTE: u32 = 0x0;
pub const VBLANK_RELATIVE: u32 = 0x1;
pub const VBLANK_CRTC_SHIFT: u32 = 1;

#[repr(C)]
#[derive(Default)]
pub struct GemClose {
    pub handle: u32,
    pub pad: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct ClientCap {
    pub capability: u64,
    pub value: u64,
}

/// `PRIME_HANDLE_TO_FD`의 `flags`. 자식 프로세스에 넘어가지 않게 한다
pub const CLOSE_ON_EXEC: u32 = libc::O_CLOEXEC as u32;

#[repr(C)]
#[derive(Default)]
pub struct PrimeHandle {
    pub handle: u32,
    pub flags: u32,
    pub fd: i32,
}

/// 요청과 답이 겹쳐 있는 자리. `signal`은 답에서 초가 된다.
#[repr(C)]
#[derive(Default)]
pub struct WaitVblank {
    pub kind: u32,
    pub sequence: u32,
    pub signal: u64,
    pub microseconds: i64,
}

#[repr(C)]
#[derive(Default)]
pub struct Resources {
    pub fbs: u64,
    pub crtcs: u64,
    pub connectors: u64,
    pub encoders: u64,
    pub fb_count: u32,
    pub crtc_count: u32,
    pub connector_count: u32,
    pub encoder_count: u32,
    pub size_limits: [u32; 4],
}

#[repr(C)]
#[derive(Default)]
pub struct Crtc {
    pub connectors: u64,
    pub connector_count: u32,
    pub id: u32,
    pub fb: u32,
    pub x: u32,
    pub y: u32,
    pub gamma_size: u32,
    pub mode_valid: u32,
    pub mode: Mode,
}

#[repr(C)]
#[derive(Default)]
pub struct Connector {
    pub encoders: u64,
    pub modes: u64,
    pub properties: u64,
    pub values: u64,
    pub mode_count: u32,
    pub property_count: u32,
    pub encoder_count: u32,
    pub encoder: u32,
    pub id: u32,
    pub kind: u32,
    pub kind_id: u32,
    pub connection: u32,
    pub millimeters: [u32; 2],
    pub subpixel: u32,
    pub pad: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct Property {
    pub values: u64,
    pub enums: u64,
    pub id: u32,
    pub flags: u32,
    pub name: [u8; 32],
    pub value_count: u32,
    pub enum_count: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct PageFlip {
    pub crtc: u32,
    pub fb: u32,
    pub flags: u32,
    pub reserved: u32,
    pub user_data: u64,
}

#[repr(C)]
#[derive(Default)]
pub struct Planes {
    pub ids: u64,
    pub count: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct Plane {
    pub id: u32,
    pub crtc: u32,
    pub fb: u32,
    pub possible_crtcs: u32,
    pub gamma_size: u32,
    pub format_count: u32,
    pub formats: u64,
}

#[repr(C)]
#[derive(Default)]
pub struct AddFb2 {
    pub id: u32,
    pub width: u32,
    pub height: u32,
    pub format: u32,
    pub flags: u32,
    pub handles: [u32; 4],
    pub pitches: [u32; 4],
    pub offsets: [u32; 4],
    pub modifiers: [u64; 4],
}

#[repr(C)]
#[derive(Default)]
pub struct ObjectProperties {
    pub ids: u64,
    pub values: u64,
    pub count: u32,
    pub object: u32,
    pub kind: u32,
}

#[repr(C)]
#[derive(Default)]
pub struct Atomic {
    pub flags: u32,
    pub object_count: u32,
    pub objects: u64,
    pub property_counts: u64,
    pub properties: u64,
    pub values: u64,
    pub reserved: u64,
    pub user_data: u64,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 값은 우분투 24.04 의 `libdrm/drm.h`를 C 로 찍은 것이다. 번호 안에 구조체 크기가 들어 있다.
    #[test]
    fn requests_match_the_kernel_header() {
        let ours = [
            GET_RESOURCES,
            GET_CRTC,
            SET_CRTC,
            GET_CONNECTOR,
            GET_PROPERTY,
            REMOVE_FB,
            PAGE_FLIP,
            GET_PLANES,
            GET_PLANE,
            GET_OBJECT_PROPERTIES,
            ADD_FB2,
            ATOMIC,
            SET_CLIENT_CAP,
            PRIME_HANDLE_TO_FD,
            PRIME_FD_TO_HANDLE,
            GEM_CLOSE,
            WAIT_VBLANK,
            AUTH_MAGIC,
        ];
        let header = [
            0xc040_64a0,
            0xc068_64a1,
            0xc068_64a2,
            0xc050_64a7,
            0xc040_64aa,
            0xc004_64af,
            0xc018_64b0,
            0xc010_64b5,
            0xc020_64b6,
            0xc020_64b9,
            0xc068_64b8,
            0xc038_64bc,
            0x4010_640d,
            0xc00c_642d,
            0xc00c_642e,
            0x4008_6409,
            0xc018_643a,
            0x4004_6411,
        ];
        assert_eq!(ours, header);
        assert_eq!(size_of::<Mode>(), 0x44);
    }
}
