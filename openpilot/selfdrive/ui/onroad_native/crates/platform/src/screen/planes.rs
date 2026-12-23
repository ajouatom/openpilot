use std::rc::Rc;

use super::CameraLayer;
use super::placement::{Placement, place};
use crate::Error;
use crate::camera::BufferCache;
use crate::drm::{Card, Commit, Framebuffer, NV12, Output, PlaneState, Prop, Properties, Request};
use crate::panel::Mount;

/// plane 의 색 변환은 3x3 행렬뿐이라(`csc_v1`) 감마 곡선을 걸 수 없다. 화면 전체의 감마는 UI 색까지 바꾼다.
pub const TONE: bool = false;

const PRIMARY: u64 = 1;
/// `SDE_DRM_BLEND_OP_OPAQUE`
const OPAQUE: u64 = 1;
/// `SDE_DRM_BLEND_OP_PREMULTIPLIED`
const PREMULTIPLIED: u64 = 2;
/// DRM 의 회전은 반시계 방향이다. 시계 방향 90도가 270도다
const ROTATE_90: u64 = 1 << 1;
const ROTATE_270: u64 = 1 << 3;

const UI_NEEDS: [Prop; 4] = [Prop::Fb, Prop::Crtc, Prop::Zpos, Prop::BlendOp];
const CAMERA_NEEDS: [Prop; 17] = [
    Prop::Fb,
    Prop::Crtc,
    Prop::CrtcX,
    Prop::CrtcY,
    Prop::CrtcW,
    Prop::CrtcH,
    Prop::SrcX,
    Prop::SrcY,
    Prop::SrcW,
    Prop::SrcH,
    Prop::Rotation,
    Prop::Zpos,
    Prop::BlendOp,
    Prop::RotDstX,
    Prop::RotDstY,
    Prop::RotDstW,
    Prop::RotDstH,
];

/// 카메라 plane 에서 자리 말고 우리가 바꾸는 것. 끌 때 되돌린다
const CAMERA_STYLE: [Prop; 7] =
    [Prop::Rotation, Prop::Zpos, Prop::BlendOp, Prop::RotDstX, Prop::RotDstY, Prop::RotDstW, Prop::RotDstH];

/// 카메라와 UI 를 나눠 거는 plane 두 장.
pub struct Planes {
    ui: Properties,
    camera: Properties,
    request: Request,
    frames: BufferCache<Rc<Framebuffer>>,
    /// 화면에 나가 있는 카메라. 카메라가 새로 이어져 등록을 버려도 다음 장이 나갈 때까지는 남긴다
    shown: Option<Rc<Framebuffer>>,
    next: Option<Rc<Framebuffer>>,
    crtc: u32,
    screen: [i32; 2],
    mount: Mount,
    atomic: Atomic,
}

/// atomic 요청을 켜 둔다. 버리면 끈다.
struct Atomic(Rc<Card>);

impl Atomic {
    fn new(card: &Rc<Card>) -> Result<Self, Error> {
        card.set_atomic(true)?;
        Ok(Self(card.clone()))
    }
}

impl Drop for Atomic {
    fn drop(&mut self) {
        let _ = self.0.set_atomic(false);
    }
}

impl Planes {
    pub fn find(card: &Rc<Card>, output: &Output, mount: Mount) -> Result<Self, Error> {
        // 켜야 기본 plane 과 속성이 보인다.
        let atomic = Atomic::new(card)?;
        let mut known = Vec::new();
        for plane in card.planes()? {
            let properties = Properties::read(card, plane.id)?;
            known.push((plane, properties));
        }
        let (ui, camera) = choose(&known, output)?;
        Ok(Self {
            ui: known[ui].1.clone(),
            camera: known[camera].1.clone(),
            request: Request::default(),
            frames: BufferCache::new(),
            shown: None,
            next: None,
            crtc: output.crtc,
            screen: [output.mode.height.into(), output.mode.width.into()],
            mount,
            atomic,
        })
    }

    /// 걸 수 있는지 커널에 묻기만 한다.
    pub fn test(&mut self, ui: u32, layer: &CameraLayer<'_>) -> Result<(), Error> {
        self.fill(ui, Some(layer))?;
        self.request.commit(&self.atomic.0, Commit::Test).map_err(Error::os("plane 두 장 시험"))
    }

    /// 화면에 나가면 `token`으로 알린다. 나간 뒤에 [`Self::settle`]을 부른다.
    pub fn commit(&mut self, ui: u32, layer: Option<&CameraLayer<'_>>, token: u64) -> Result<(), Error> {
        self.fill(ui, layer)?;
        self.request.commit(&self.atomic.0, Commit::Event(token)).map_err(Error::os("plane 두 장"))
    }

    /// 방금 건 것이 화면에 나갔다. 앞 카메라 버퍼를 놓는다.
    pub fn settle(&mut self) {
        self.shown = self.next.take();
    }

    /// 카메라를 끄고 UI plane 을 처음처럼 되돌린다. `fb`가 있으면 그 그림을 함께 건다.
    pub fn close(mut self, fb: Option<u32>) -> Result<(), Error> {
        self.request.clear();
        let undo = [Prop::Zpos, Prop::BlendOp].map(|prop| (prop, self.ui.value(prop)));
        self.request.plane(&self.ui, undo.into_iter().chain(fb.map(|fb| (Prop::Fb, u64::from(fb)))));
        let undo = CAMERA_STYLE.map(|prop| (prop, self.camera.value(prop)));
        self.request.plane(&self.camera, undo.into_iter().chain([(Prop::Fb, 0), (Prop::Crtc, 0)]));
        self.request.commit(&self.atomic.0, Commit::Wait).map_err(Error::os("plane 끄기"))
    }

    fn fill(&mut self, ui: u32, layer: Option<&CameraLayer<'_>>) -> Result<(), Error> {
        self.request.clear();
        self.request
            .plane(&self.ui, [(Prop::Fb, ui.into()), (Prop::Zpos, 1), (Prop::BlendOp, PREMULTIPLIED)]);
        self.next = None;
        let Some(layer) = layer else {
            self.request.plane(&self.camera, [(Prop::Fb, 0), (Prop::Crtc, 0)]);
            return Ok(());
        };
        let buffer = &layer.buffer;
        let frame = [buffer.width, buffer.height];
        let placed = place(frame, layer.video, layer.clip, self.screen, self.mount)
            .ok_or_else(|| Error::new("카메라를 plane 에 놓을 수 없습니다"))?;
        let make = || Framebuffer::of_camera(&self.atomic.0, buffer).map(Rc::new);
        let fb = self.frames.get(buffer.key, make)?.clone();
        self.request.plane(&self.camera, camera_values(&placed, fb.id, self.crtc, self.mount));
        self.next = Some(fb);
        Ok(())
    }
}

/// UI 는 raylib 이 쓰던 기본 plane, 카메라는 아무도 안 쓰고 NV12 를 돌려 가며 읽을 수 있는 plane.
fn choose(planes: &[(PlaneState, Properties)], output: &Output) -> Result<(usize, usize), Error> {
    let ui = planes.iter().position(|(plane, properties)| {
        plane.crtc == output.crtc && properties.value(Prop::Type) == PRIMARY && properties.has(&UI_NEEDS)
    });
    let ui = ui.ok_or_else(|| Error::new("UI 를 겹쳐 놓을 plane 이 없습니다"))?;
    let camera = planes.iter().enumerate().position(|(at, (plane, properties))| {
        at != ui
            && plane.crtc == 0
            && plane.possible_crtcs & (1 << output.crtc_index) != 0
            && plane.formats.contains(&NV12)
            && properties.has(&CAMERA_NEEDS)
    });
    Ok((ui, camera.ok_or_else(|| Error::new("카메라를 돌려 놓을 plane 이 없습니다"))?))
}

fn camera_values(placed: &Placement, fb: u32, crtc: u32, mount: Mount) -> [(Prop, u64); CAMERA_NEEDS.len()] {
    let [sx, sy, sw, sh] = placed.source.map(|px| u64::from(px) << 16);
    let [rw, rh] = placed.rotated.map(|px| u64::from(px) << 16);
    // 자리는 부호 있는 수라 64 비트로 늘려 담는다.
    let [x, y, w, h] = placed.panel.map(|px| i64::from(px) as u64);
    let rotation = match mount {
        Mount::Clockwise => ROTATE_270,
        Mount::Counterclockwise => ROTATE_90,
    };
    [
        (Prop::Fb, fb.into()),
        (Prop::Crtc, crtc.into()),
        (Prop::CrtcX, x),
        (Prop::CrtcY, y),
        (Prop::CrtcW, w),
        (Prop::CrtcH, h),
        (Prop::SrcX, sx),
        (Prop::SrcY, sy),
        (Prop::SrcW, sw),
        (Prop::SrcH, sh),
        (Prop::Rotation, rotation),
        (Prop::Zpos, 0),
        (Prop::BlendOp, OPAQUE),
        (Prop::RotDstX, 0),
        (Prop::RotDstY, 0),
        (Prop::RotDstW, rw),
        (Prop::RotDstH, rh),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drm::Mode;

    const CRTC: u32 = 90;

    fn output() -> Output {
        Output { connector: 1, crtc: CRTC, crtc_index: 0, mode: Mode::default() }
    }

    fn plane(id: u32, crtc: u32, formats: &[u32]) -> PlaneState {
        PlaneState { id, crtc, possible_crtcs: 0b1, formats: formats.to_vec() }
    }

    fn primary() -> (PlaneState, Properties) {
        (plane(10, CRTC, &[NV12]), Properties::full(10).with(Prop::Type, PRIMARY))
    }

    #[test]
    fn picks_a_free_plane_that_can_turn_nv12() {
        let planes = [
            (plane(9, 0, &[NV12]), Properties::full(9).without(Prop::RotDstW)),
            primary(),
            (plane(11, 0, &[0]), Properties::full(11)),
            (plane(12, 77, &[NV12]), Properties::full(12)),
            (PlaneState { possible_crtcs: 0b10, ..plane(13, 0, &[NV12]) }, Properties::full(13)),
            (plane(14, 0, &[NV12]), Properties::full(14)),
        ];
        assert_eq!(choose(&planes, &output()).unwrap(), (1, 5));
        assert!(choose(&planes[..5], &output()).is_err());
        assert!(choose(&planes[2..], &output()).is_err());
    }

    #[test]
    fn a_kernel_without_blending_is_not_used() {
        let (state, properties) = primary();
        let planes =
            [(state, properties.without(Prop::BlendOp)), (plane(14, 0, &[NV12]), Properties::full(14))];
        assert!(choose(&planes, &output()).is_err());
    }

    #[test]
    fn camera_values_cover_everything_it_needs() {
        let placed = Placement { source: [2, 4, 6, 8], panel: [-1, 3, 5, 7], rotated: [8, 6] };
        let values = camera_values(&placed, 55, CRTC, Mount::Clockwise);
        assert_eq!(values.map(|(prop, _)| prop), CAMERA_NEEDS);
        let value = |wanted| values.iter().find(|(prop, _)| *prop == wanted).unwrap().1;
        assert_eq!(value(Prop::CrtcX), u64::MAX);
        assert_eq!(value(Prop::SrcW), 6 << 16);
        assert_eq!(value(Prop::RotDstW), 8 << 16);
        assert_eq!(value(Prop::Rotation), ROTATE_270);
    }
}
