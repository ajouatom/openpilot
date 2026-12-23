//! 푼 주행 기록(rlog)의 메시지를 제 속도로 보내고 회색 도로 영상을 함께 낸다.
//! PC 에서 네이티브 라이브러리를 기기에서처럼 돌려 볼 때 쓴다. 받는 쪽과 `OPENPILOT_PREFIX`를 맞춘다.
//!
//! `publish <rlog> [seconds]`. 기록이 먼저 끝나면 처음부터 다시 보낸다.

use std::error::Error;
use std::ffi::{CString, c_char, c_int};
use std::time::{Duration, Instant};

use ingest::rlog::Events;
use ingest::{CameraStream, Service};

#[repr(C)]
struct Queue([u8; 0]);
#[repr(C)]
struct Server([u8; 0]);

unsafe extern "C" {
    fn ingest_fake_publisher(name: *const c_char, size: usize) -> *mut Queue;
    fn ingest_fake_publish(queue: *mut Queue, data: *const u8, size: usize) -> bool;
    fn ingest_fake_camera(stream: c_int, width: usize, height: usize, stride: usize) -> *mut Server;
    fn ingest_fake_camera_send(server: *mut Server, stream: c_int, frame_id: u32, shade: u8);
    fn ingest_fake_camera_stop(server: *mut Server);
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let log = std::fs::read(args.next().ok_or("기록 파일이 필요합니다")?)?;
    let length = Duration::from_secs(args.next().map_or(Ok(60), |text| text.parse())?);
    let queues: Vec<_> = Service::ALL
        .iter()
        .map(|service| {
            let name = CString::new(service.name()).expect("서비스 이름에 0 이 없다");
            // SAFETY: 이름은 0 으로 끝난다. 큐는 끝날 때까지 둔다.
            unsafe { ingest_fake_publisher(name.as_ptr(), service.queue_bytes()) }
        })
        .collect();
    let stream = CameraStream::Road as c_int;
    // SAFETY: 값만 넘긴다.
    let camera = unsafe { ingest_fake_camera(stream, 1928, 1208, 2048) };

    let started = Instant::now();
    let mut frame = 0;
    while started.elapsed() < length {
        let (round, mut first) = (Instant::now(), None);
        for event in Events::new(&log) {
            let event = event?;
            let Some(service) = event.service else { continue };
            let first = *first.get_or_insert(event.logged_ns);
            let at = Duration::from_nanos(event.logged_ns.saturating_sub(first));
            if started.elapsed() > length {
                break;
            }
            std::thread::sleep(at.saturating_sub(round.elapsed()));
            let queue = Service::ALL.iter().position(|other| *other == service).map(|i| queues[i]);
            let Some(queue) = queue.filter(|queue| !queue.is_null()) else { continue };
            if service == Service::ModelV2 {
                frame += 1;
                let shade = 90 + (frame % 60) as u8;
                // SAFETY: 서버는 살아 있다.
                unsafe { ingest_fake_camera_send(camera, stream, frame, shade) };
            }
            // SAFETY: 큐는 살아 있고 자료는 부르는 동안 그대로다.
            unsafe { ingest_fake_publish(queue, event.bytes.as_ptr(), event.bytes.len()) };
        }
    }
    // SAFETY: 한 번만 멈춘다.
    unsafe { ingest_fake_camera_stop(camera) };
    println!("영상 {frame}장을 보냈습니다.");
    Ok(())
}
