//! 패널에 그림을 내보낸다.
//!
//! 화면을 raylib 과 번갈아 쓴다. [`Screen::acquire`]로 쥐고 [`Screen::release`]로 raylib 의 그림을 되돌려 놓는다.
//! GL 컨텍스트와 버퍼는 그 사이에도 남아 있으므로, 한 번 만들어 끝까지 쓰고 화면만 주고받는다.
//! 내보내는 방법은 두 가지다.
//! - 합성: 카메라까지 한 장에 그려 기본 plane 의 페이지를 넘긴다. raylib 과 같은 길이라 늘 된다.
//! - plane 두 장: 카메라 버퍼를 아래 plane 에 바로 걸고 투명한 UI 를 위에 얹는다. 시험해 본 뒤에만 쓴다.

mod pace;
mod placement;
mod planes;

use std::os::fd::BorrowedFd;
use std::rc::Rc;

use crate::Error;
use crate::camera::{BufferKey, CameraBuffer};
use crate::drm::{Card, CrtcState, Due, Framebuffer, Output, export, page_flip, vblank_count, wait_vblank};
use crate::egl::{ImportedTexture, Window};
use crate::gbm::{self, Buffer};
use crate::panel::Mount;
use pace::Pace;
use planes::Planes;

/// 화면(가로) px 의 네모.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Area {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

/// 아래 plane 에 걸 카메라.
#[derive(Clone, Copy, Debug)]
pub struct CameraLayer<'a> {
    pub buffer: CameraBuffer<'a>,
    /// 영상 전체를 놓을 자리. 화면 밖으로 나가도 된다
    pub video: Area,
    /// 이 안만 보인다
    pub clip: Area,
}

/// 카메라를 plane 으로 걸 때 할 수 있는 것.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlaneAbility {
    /// `scene::CameraView`의 채도·대비·밝기·감마를 걸 수 있는지. 거짓이면 카메라가 있는 그대로 나온다
    pub tone: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shown {
    /// 화면에 나갔다
    Yes,
    /// GPU 가 제때 끝내지 못해 이 장을 버렸다. 앞 그림이 그대로 있다
    Late,
    /// 카메라 plane 이 거절됐다. plane 을 껐으니 이 장부터 합성으로 다시 그린다
    PlaneRefused,
}

/// GBM 은 몇 장을 돌려쓴다. 이보다 많으면 버퍼가 새로 만들어지고 있는 것이라 오래된 등록을 버린다.
const MAX_FRAMES: usize = 8;

// 버려지는 차례가 중요하다. 등록한 버퍼 → 텍스처 → GL → DRM.
pub struct Screen {
    planes: Option<Planes>,
    frames: Vec<(Buffer, Framebuffer)>,
    /// 지금 화면에 나가 있는 우리 버퍼
    shown: Option<Buffer>,
    /// 방금 넘긴 그림이 나갈 때와, 그때까지 화면이 읽고 있을 앞 버퍼
    due: Option<Due>,
    leaving: Option<Buffer>,
    pace: Pace,
    camera: ImportedTexture,
    /// 화면에 나간 그림을 다시 읽는 텍스처. 녹화할 때만 있다
    copied: Option<ImportedTexture>,
    window: Window,
    /// 쥐기 전의 화면. 쥐고 있을 때만 있다
    saved: Option<CrtcState>,
    output: Output,
    mount: Mount,
    card: Rc<Card>,
}

impl Screen {
    /// 그릴 준비만 한다. 화면은 아직 바뀌지 않는다. `drm`은 복제해 쓰므로 닫지 않는다.
    /// 만든 스레드에서만 쓴다. `first`면 GPU 가 다른 일을 하던 중에도 이 그림을 먼저 그린다.
    pub fn open(drm: BorrowedFd<'_>, first: bool) -> Result<Self, Error> {
        let card = Rc::new(Card::new(drm)?);
        let output = Output::find(&card)?;
        let device = gbm::Device::new(card.fd())?;
        let window = Window::new(device, panel(&output), first)?;
        let camera = window.imported_texture()?;
        Ok(Self {
            planes: None,
            frames: Vec::with_capacity(MAX_FRAMES),
            shown: None,
            due: None,
            leaving: None,
            pace: Pace::new(output.mode.refresh),
            camera,
            copied: None,
            window,
            saved: None,
            output,
            mount: Mount::detect(),
            card,
        })
    }

    /// 지금까지 고르게 머물지 못한 그림의 수.
    pub fn uneven(&self) -> u64 {
        self.pace.uneven
    }

    /// 그릴 때 쓰는 GL. 이것으로 만든 것은 `Screen`보다 먼저 버린다.
    pub fn gl(&self) -> &Rc<glow::Context> {
        self.window.gl()
    }

    /// 그릴 면(세로 패널)의 폭과 높이 px.
    pub fn panel_size(&self) -> [u32; 2] {
        panel(&self.output)
    }

    /// 화면(가로)의 폭과 높이 px.
    pub fn size(&self) -> [u32; 2] {
        let [width, height] = self.panel_size();
        [height, width]
    }

    pub fn mount(&self) -> Mount {
        self.mount
    }

    /// 합성으로 그릴 때 쓸 카메라 텍스처. `raster::gles::Video::External`에 넘긴다.
    pub fn camera_texture(&mut self, buffer: &CameraBuffer<'_>) -> Result<glow::Texture, Error> {
        self.camera.show(buffer)
    }

    /// 지금 화면에 나가 있는 그림을 비추는 텍스처. 다음 [`Self::present`] 전에 읽기를 맡긴다. 화면에 거는 방법은 그대로다.
    /// 메모리의 첫 줄이 패널 맨 위이고, 패널 색 보정까지 끝난 그림이다.
    pub fn shown_texture(&mut self) -> Result<glow::Texture, Error> {
        let shown = self.shown.ok_or_else(|| Error::new("아직 그림이 나가지 않았습니다"))?;
        let copied = match &mut self.copied {
            Some(copied) => copied,
            None => self.copied.insert(self.window.imported_texture()?),
        };
        // 표면은 버퍼 몇 장을 끝까지 돌려쓰므로 번호가 곧 이름이다.
        let key = BufferKey { stream: 0, session: 0, index: shown.handle as usize };
        copied.show_ui(key, panel(&self.output), shown.stride, || export(&self.card, shown.handle))
    }

    /// [`Self::shown_texture`]를 다 썼다.
    pub fn forget_shown_texture(&mut self) {
        self.copied = None;
    }

    /// 카메라 버퍼로 만들어 둔 것을 모두 버린다. 붙들고 있으면 camerad 가 끝나도 버퍼의 메모리가 돌아가지 않는다.
    /// 전에 준 [`Self::camera_texture`]는 더 쓸 수 없다.
    pub fn forget_camera(&mut self) -> Result<(), Error> {
        // 텍스처도 마지막 버퍼를 물고 있어 통째로 바꾼다.
        self.camera = self.window.imported_texture()?;
        Ok(())
    }

    /// 화면을 쥔다. raylib 이 멈춘 뒤에 부른다. 첫 그림을 내보낼 때까지 raylib 의 그림이 남아 있다.
    pub fn acquire(&mut self) -> Result<(), Error> {
        if self.saved.is_none() {
            self.saved = Some(self.output.state(&self.card)?);
        }
        Ok(())
    }

    /// 카메라 plane 을 쓸 수 있는지 커널에 묻는다. 화면은 바뀌지 않는다. 우리 그림이 한 장 나간 뒤에 부른다.
    /// 되면 다음 [`Self::present`]부터 카메라를 줄 수 있다.
    pub fn try_camera_plane(&mut self, layer: &CameraLayer<'_>) -> Result<PlaneAbility, Error> {
        let ability = PlaneAbility { tone: planes::TONE };
        if self.planes.is_some() {
            return Ok(ability);
        }
        let ui = self.shown_fb().ok_or_else(|| Error::new("아직 그림이 나가지 않았습니다"))?;
        let mut planes = Planes::find(&self.card, &self.output, self.mount)?;
        planes.test(ui, layer)?;
        self.planes = Some(planes);
        Ok(ability)
    }

    /// 앞 그림이 화면에 나가기를 기다리고 그 앞의 버퍼를 놓는다. 넘김은 한 번에 하나만 걸 수 있다.
    fn settle(&mut self) -> Result<(), Error> {
        if let Some(due) = self.due.take() {
            due.wait(&self.card, &self.output)?;
            if let Some(planes) = &mut self.planes {
                planes.settle();
            }
        }
        if let Some(old) = self.leaving.take() {
            self.window.buffers.release(old);
        }
        Ok(())
    }

    /// 그린 것을 내보낸다. 화면에 나가는 것은 다음에 부를 때 기다린다. `layer`는 [`Self::try_camera_plane`]이 된 뒤에만 준다.
    /// 카메라 plane 을 쓰다가 `None`을 주면 카메라만 끈다.
    pub fn present(&mut self, layer: Option<&CameraLayer<'_>>) -> Result<Shown, Error> {
        if self.saved.is_none() {
            return Err(Error::new("화면을 쥐고 있지 않습니다"));
        }
        if self.planes.is_none() && layer.is_some() {
            return Err(Error::new("카메라 plane 을 시험하지 않았습니다"));
        }
        // 앞 그림이 나가기를 기다리는 것은 다 그린 뒤다. 그리는 버퍼는 셋이라 먼저 그려도 화면이 읽는 것과 겹치지 않는다.
        let Some(buffer) = self.window.finish()? else { return Ok(Shown::Late) };
        let shown = self.register(buffer).and_then(|fb| {
            self.settle()?;
            self.hold()?;
            self.show(fb, layer)
        });
        match shown {
            Ok(true) => {
                self.leaving = self.shown.replace(buffer);
                Ok(Shown::Yes)
            }
            Ok(false) => {
                self.window.buffers.release(buffer);
                Ok(Shown::PlaneRefused)
            }
            Err(error) => {
                self.window.buffers.release(buffer);
                Err(error)
            }
        }
    }

    /// 켰던 plane 을 끄고 쥐기 전의 그림을 다시 건다. 돌아온 뒤에는 화면을 건드리지 않는다.
    pub fn release(&mut self) -> Result<(), Error> {
        let Some(saved) = self.saved else { return Ok(()) };
        // 화면이 멈췄어도 되돌려 본다. 앞 버퍼는 되돌린 그림이 나간 뒤에 놓는다.
        let settled = self.settle();
        // plane 을 끄지 못해도 그림은 되돌린다. 등록을 버리면 커널이 카메라 plane 을 끈다.
        let closed =
            self.planes.take().map_or(Ok(()), |planes| planes.close(Some(saved.fb).filter(|fb| *fb != 0)));
        let returned = |screen: &mut Self| screen.flip(saved.fb).and_then(|()| screen.settle());
        if settled.is_err() || saved.mode.is_none() || saved.fb == 0 || returned(self).is_err() {
            self.output.restore(&self.card, saved)?;
        }
        self.saved = None;
        self.due = None;
        self.pace.stop();
        if let Some(old) = self.leaving.take() {
            self.window.buffers.release(old);
        }
        if let Some(old) = self.shown.take() {
            self.window.buffers.release(old);
        }
        closed
    }

    /// 앞 그림이 아직 덜 머물렀으면 기다린다.
    fn hold(&mut self) -> Result<(), Error> {
        match self.pace.hold(vblank_count(&self.card, &self.output)?) {
            Some(goal) => wait_vblank(&self.card, &self.output, goal),
            None => Ok(()),
        }
    }

    /// 넘김을 건 바로 뒤에 부른다.
    fn flipped(&mut self) -> Result<(), Error> {
        let now = vblank_count(&self.card, &self.output)?;
        self.due = Some(Due::after(now));
        self.pace.flipped(now);
        Ok(())
    }

    /// 새 그림을 건다. 카메라 plane 이 거절됐으면 거짓.
    fn show(&mut self, fb: u32, layer: Option<&CameraLayer<'_>>) -> Result<bool, Error> {
        if let Some(planes) = &mut self.planes {
            if planes.commit(fb, layer).is_ok() {
                self.flipped()?;
                return Ok(true);
            }
            if let Some(planes) = self.planes.take() {
                planes.close(None)?;
            }
            return Ok(false);
        }
        let flipped = self.flip(fb);
        // 꺼져 있거나 다른 형식이 걸려 있으면 페이지를 넘길 수 없다. 처음 한 번은 모드부터 잡는다.
        if flipped.is_err() && self.shown.is_none() {
            return self.output.light(&self.card, fb).map(|()| true);
        }
        flipped.map(|()| true)
    }

    fn flip(&mut self, fb: u32) -> Result<(), Error> {
        page_flip(&self.card, &self.output, fb)?;
        self.flipped()
    }

    /// 버퍼의 프레임버퍼 번호. 처음 보는 버퍼면 등록한다.
    fn register(&mut self, buffer: Buffer) -> Result<u32, Error> {
        if let Some(fb) = self.fb_of(buffer) {
            return Ok(fb);
        }
        let fb = Framebuffer::of_ui(&self.card, buffer.handle, self.panel_size(), buffer.stride)?;
        let id = fb.id;
        if self.frames.len() == MAX_FRAMES {
            self.frames.remove(0);
        }
        self.frames.push((buffer, fb));
        Ok(id)
    }

    fn fb_of(&self, buffer: Buffer) -> Option<u32> {
        self.frames.iter().find(|(known, _)| *known == buffer).map(|(_, fb)| fb.id)
    }

    fn shown_fb(&self) -> Option<u32> {
        self.shown.and_then(|buffer| self.fb_of(buffer))
    }
}

impl Drop for Screen {
    fn drop(&mut self) {
        let _ = self.release();
    }
}

fn panel(output: &Output) -> [u32; 2] {
    [output.mode.width.into(), output.mode.height.into()]
}
