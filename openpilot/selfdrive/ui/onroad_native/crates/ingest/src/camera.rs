//! camerad 의 영상. 만든 스레드로만 깨우는 신호가 오므로 렌더 스레드에서 만들고 쓴다.

use std::ffi::c_int;
use std::marker::PhantomData;
use std::os::fd::BorrowedFd;
use std::ptr::{self, NonNull};
use std::sync::atomic::{AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// `onroad/cameraview.py` `CONNECTION_RETRY_INTERVAL`
const RETRY_EVERY: Duration = Duration::from_millis(200);

/// 프로세스에서 지금까지 이은 횟수. `Camera`를 새로 열어도 앞의 연결과 번호가 겹치지 않는다.
static CONNECTIONS: AtomicU32 = AtomicU32::new(0);

#[repr(C)]
struct RawCamera {
    _private: [u8; 0],
}

#[repr(C)]
struct RawFrame {
    data: *const u8,
    len: usize,
    width: usize,
    height: usize,
    stride: usize,
    uv_offset: usize,
    index: usize,
    timestamp_sof: u64,
    timestamp_eof: u64,
    frame_id: u32,
    fd: i32,
}

unsafe extern "C" {
    fn ingest_camera_open(stream: c_int) -> *mut RawCamera;
    fn ingest_camera_close(camera: *mut RawCamera);
    fn ingest_camera_connected(camera: *const RawCamera) -> bool;
    fn ingest_camera_connect(camera: *mut RawCamera) -> bool;
    fn ingest_camera_receive(camera: *mut RawCamera, timeout_ms: c_int, out: *mut RawFrame) -> bool;
}

/// `VisionStreamType`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(i32)]
pub enum CameraStream {
    Road = 0,
    Driver = 1,
    WideRoad = 2,
}

pub struct Camera {
    raw: NonNull<RawCamera>,
    session: u32,
    tried_at: Option<Instant>,
    /// 다른 스레드로 넘기지 못하게 한다.
    _thread: PhantomData<*const ()>,
}

/// NV12 한 장. camerad 가 돌려쓰는 버퍼를 빌린 것이라 다음 `receive` 전까지만 쓴다.
#[derive(Clone, Copy, Debug)]
pub struct CameraFrame<'a> {
    /// 버퍼의 dma-buf. PC 에서는 공유 메모리 파일이다
    pub fd: BorrowedFd<'a>,
    /// 연결마다 다른 번호. 바뀌면 fd 로 만들어 둔 것을 모두 버려야 한다
    pub session: u32,
    /// 한 연결 안에서 버퍼의 번호
    pub index: usize,
    pub width: usize,
    pub height: usize,
    /// 한 줄의 바이트 수. 밝기와 색이 같다
    pub stride: usize,
    /// 색 평면이 시작하는 곳
    pub uv_offset: usize,
    pub frame_id: u32,
    pub start_ns: u64,
    pub end_ns: u64,
    data: *const u8,
    len: usize,
}

impl Camera {
    pub fn open(stream: CameraStream) -> Self {
        // SAFETY: 값만 넘긴다. 심은 늘 새로 만든 것을 돌려준다.
        let raw = unsafe { ingest_camera_open(stream as c_int) };
        let raw = NonNull::new(raw).expect("C++ new 는 NULL 을 주지 않는다");
        Self { raw, session: 0, tried_at: None, _thread: PhantomData }
    }

    pub fn connected(&self) -> bool {
        // SAFETY: `raw`는 살아 있다.
        unsafe { ingest_camera_connected(self.raw.as_ptr()) }
    }

    /// 가장 새 한 장을 받는다. 끊겨 있으면 사이를 두고 다시 잇는다.
    pub fn receive(&mut self, timeout: Duration) -> Option<CameraFrame<'_>> {
        if !self.connected() && !self.reconnect() {
            return None;
        }
        let timeout_ms = c_int::try_from(timeout.as_millis()).unwrap_or(c_int::MAX);
        let mut raw = RawFrame::EMPTY;
        // SAFETY: `raw`는 살아 있고 `out`은 쓸 수 있는 자리다.
        let received = unsafe { ingest_camera_receive(self.raw.as_ptr(), timeout_ms, &mut raw) };
        received.then(|| self.frame(raw))
    }

    fn reconnect(&mut self) -> bool {
        if self.tried_at.is_some_and(|at| at.elapsed() < RETRY_EVERY) {
            return false;
        }
        self.tried_at = Some(Instant::now());
        // SAFETY: `raw`는 살아 있고, `&mut self`라서 빌려 준 버퍼가 남아 있지 않다.
        let connected = unsafe { ingest_camera_connect(self.raw.as_ptr()) };
        if connected {
            self.session = CONNECTIONS.fetch_add(1, Ordering::Relaxed) + 1;
        }
        connected
    }

    fn frame(&self, raw: RawFrame) -> CameraFrame<'_> {
        CameraFrame {
            // SAFETY: 버퍼의 fd 는 다시 이을 때까지 열려 있고, 그러려면 `&mut self`가 있어야 한다.
            fd: unsafe { BorrowedFd::borrow_raw(raw.fd) },
            session: self.session,
            index: raw.index,
            width: raw.width,
            height: raw.height,
            stride: raw.stride,
            uv_offset: raw.uv_offset,
            frame_id: raw.frame_id,
            start_ns: raw.timestamp_sof,
            end_ns: raw.timestamp_eof,
            data: raw.data,
            len: raw.len,
        }
    }
}

impl CameraFrame<'_> {
    /// 버퍼가 펼쳐진 자리. 영상 압축 칩에 `fd`와 함께 넘긴다
    pub fn memory(&self) -> *const [u8] {
        ptr::slice_from_raw_parts(self.data, self.len)
    }

    /// 버퍼 전체. dma-buf 를 텍스처로 바로 쓰지 못할 때 올리거나 밝기를 잴 때 쓴다.
    ///
    /// # Safety
    /// camerad 가 이 버퍼를 다시 쓰기 전에, 곧 받은 프레임 안에서 다 읽어야 한다.
    pub unsafe fn pixels(&self) -> &[u8] {
        // SAFETY: 연결된 동안 `len`바이트가 펼쳐져 있고, 덮어쓰이지 않음은 부르는 쪽이 지킨다.
        unsafe { std::slice::from_raw_parts(self.data, self.len) }
    }
}

impl RawFrame {
    const EMPTY: Self = Self {
        data: ptr::null(),
        len: 0,
        width: 0,
        height: 0,
        stride: 0,
        uv_offset: 0,
        index: 0,
        timestamp_sof: 0,
        timestamp_eof: 0,
        frame_id: 0,
        fd: -1,
    };
}

impl Drop for Camera {
    fn drop(&mut self) {
        // SAFETY: `open`이 만든 것을 한 번만 닫는다.
        unsafe { ingest_camera_close(self.raw.as_ptr()) }
    }
}
