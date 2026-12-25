//! 로컬 msgq·VisionIPC 로 실제로 보내고 받는다. 임시 prefix 를 써서 다른 openpilot 과 섞이지 않는다.

use std::ffi::{CString, c_char, c_int};
use std::fs;
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use ingest::{Bus, Camera, CameraStream, Service};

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

/// 메시지 큐가 놓이는 임시 폴더.
struct Prefix(PathBuf);

impl Prefix {
    fn new() -> Self {
        let name = format!("ingest-test-{}", std::process::id());
        let dir = PathBuf::from(format!("/dev/shm/msgq_{name}"));
        fs::create_dir(&dir).unwrap();
        // SAFETY: 시험이 하나뿐이고 아직 스레드를 만들지 않았다.
        unsafe { std::env::set_var("OPENPILOT_PREFIX", &name) };
        Self(dir)
    }
}

impl Drop for Prefix {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn publisher(service: Service) -> *mut Queue {
    let name = CString::new(service.name()).unwrap();
    // SAFETY: 이름은 0 으로 끝난다.
    let queue = unsafe { ingest_fake_publisher(name.as_ptr(), service.queue_bytes()) };
    assert!(!queue.is_null());
    queue
}

fn publish(queue: *mut Queue, bytes: &[u8]) {
    // SAFETY: 큐는 살아 있고 자료는 호출하는 동안 그대로다.
    assert!(unsafe { ingest_fake_publish(queue, bytes.as_ptr(), bytes.len()) });
}

fn drain(bus: &mut Bus) -> Vec<(Service, Vec<u8>)> {
    let mut received = Vec::new();
    bus.drain(|service, bytes| received.push((service, bytes.to_vec())));
    received
}

// 환경 변수를 함께 쓰므로 시험을 하나로 둔다.
#[test]
fn messages_and_frames_arrive() {
    let _prefix = Prefix::new();
    messages();
    camera();
    let now = ingest::now();
    assert!(now.monotonic_s > 0.0 && now.local.hour < 24 && (1..=12).contains(&now.local.month));
}

fn messages() {
    let (car, model) = (publisher(Service::CarState), publisher(Service::ModelV2));
    let mut bus = Bus::open().unwrap();
    assert!(drain(&mut bus).is_empty());

    publish(car, b"older");
    publish(car, b"newer");
    publish(model, b"model");
    let expected = [(Service::ModelV2, b"model".to_vec()), (Service::CarState, b"newer".to_vec())];
    assert_eq!(drain(&mut bus), expected, "서비스마다 가장 새것 하나");
    assert!(drain(&mut bus).is_empty());

    waits_through_other_messages(&mut bus);
    only_the_awaited_service_wakes(&mut bus);
    keeps_waking_after_losing_its_place(&mut bus);
    leaving_makes_room(&mut bus);
}

/// 자리가 마흔뿐이어도 돌려주고 나가면 얼마든지 드나들 수 있고, 남은 구독은 받을 것을 놓치지 않는다.
fn leaving_makes_room(bus: &mut Bus) {
    let car = publisher(Service::CarState);
    drain(bus);
    publish(car, b"kept");
    for _ in 0..100 {
        Bus::open().unwrap().leave();
    }
    assert_eq!(drain(bus), [(Service::CarState, b"kept".to_vec())]);
}

/// 부른 스레드가 스스로 잠든 횟수.
fn naps() -> u64 {
    let status = fs::read_to_string("/proc/thread-self/status").unwrap();
    let line = status.lines().find_map(|line| line.strip_prefix("voluntary_ctxt_switches:"));
    line.unwrap().trim().parse().unwrap()
}

fn only_the_awaited_service_wakes(bus: &mut Bus) {
    let busy = thread::spawn(|| {
        let car = publisher(Service::CarState);
        for _ in 0..200 {
            publish(car, b"noise");
            thread::sleep(Duration::from_millis(1));
        }
    });
    let mut before = naps();
    // 보내는 쪽이 새로 켜지면 다시 구독해 번호가 새로 매겨진다. 첫 바퀴에 읽은 뒤로는 다시 조용해야 한다.
    for round in 0..4 {
        assert!(!bus.wait(Service::ModelV2, Duration::from_millis(40)));
        let (received, after) = (drain(bus).len(), naps());
        assert!(round == 0 || (received == 1 && after - before < 10), "{received}개, {}번", after - before);
        before = after;
    }
    busy.join().unwrap();
}

/// 구독 자리(서비스마다 마흔)가 넘치면 msgq 는 모두 내보낸다. 그 뒤에도 기다리던 것이 오면 깨야 한다.
fn keeps_waking_after_losing_its_place(bus: &mut Bus) {
    let model = publisher(Service::ModelV2) as usize;
    assert!(!bus.wait(Service::ModelV2, Duration::ZERO));
    let others: Vec<Bus> = (0..41).map(|_| Bus::open().unwrap()).collect();
    drain(bus);
    for _ in 0..3 {
        let late = thread::spawn(move || {
            thread::sleep(Duration::from_millis(30));
            publish(model as *mut Queue, b"model");
        });
        let start = Instant::now();
        assert!(bus.wait(Service::ModelV2, Duration::from_secs(5)));
        assert!(start.elapsed() < Duration::from_secs(1), "신호를 받지 못했다");
        late.join().unwrap();
        assert_eq!(drain(bus), [(Service::ModelV2, b"model".to_vec())]);
    }
    drop(others);
}

/// 다른 서비스가 신호로 계속 깨워도 시간 제한을 지키고, 기다리던 것이 오면 바로 돌아온다.
fn waits_through_other_messages(bus: &mut Bus) {
    let busy = thread::spawn(|| {
        let car = publisher(Service::CarState);
        let model = publisher(Service::ModelV2);
        for i in 0..100 {
            publish(car, b"noise");
            if i == 60 {
                publish(model, b"late");
            }
            thread::sleep(Duration::from_millis(5));
        }
    });
    let start = Instant::now();
    assert!(!bus.wait(Service::ModelV2, Duration::from_millis(100)));
    let waited = start.elapsed();
    assert!(waited >= Duration::from_millis(95), "너무 일찍 돌아왔다: {waited:?}");
    assert!(bus.wait(Service::ModelV2, Duration::from_secs(5)));
    busy.join().unwrap();
    let late = drain(bus).into_iter().find(|(service, _)| *service == Service::ModelV2);
    assert_eq!(late.unwrap().1, b"late");
}

fn camera() {
    let stream = CameraStream::WideRoad;
    let mut camera = Camera::open(stream);
    assert!(camera.receive(Duration::ZERO).is_none() && !camera.connected());

    let server = serve(&mut camera, stream);
    // SAFETY: 서버는 살아 있다.
    unsafe {
        ingest_fake_camera_send(server, stream as c_int, 7, 40);
        ingest_fake_camera_send(server, stream as c_int, 8, 90);
    }
    let frame = camera.receive(Duration::from_secs(1)).unwrap();
    let first = frame.session;
    assert_eq!((frame.frame_id, frame.start_ns, frame.end_ns), (8, 80, 85));
    assert_eq!((frame.width, frame.height, frame.stride, frame.uv_offset), (60, 40, 64, 64 * 40));
    // SAFETY: 서버가 더 보내지 않아 덮어쓰이지 않는다.
    let pixels = unsafe { frame.pixels() };
    assert_eq!(pixels.len(), 64 * 40 * 3 / 2);
    assert!(pixels.iter().all(|&value| value == 90));

    // SAFETY: 한 번만 멈춘다.
    unsafe { ingest_fake_camera_stop(server) };
    let (server, second) = serve_again(&mut camera, stream, first);
    // 카메라를 새로 열어도 앞의 연결과 번호가 겹치지 않는다. 겹치면 옛 버퍼로 만든 그림이 다시 쓰인다.
    drop(camera);
    let mut camera = Camera::open(stream);
    until(|| {
        // SAFETY: 서버는 살아 있다.
        unsafe { ingest_fake_camera_send(server, stream as c_int, 200, 10) };
        camera
            .receive(Duration::from_millis(20))
            .is_some_and(|frame| ![first, second].contains(&frame.session))
    });
    // SAFETY: 한 번만 멈춘다.
    unsafe { ingest_fake_camera_stop(server) };
}

/// 서버를 켜고 이어질 때까지 기다린다.
fn serve(camera: &mut Camera, stream: CameraStream) -> *mut Server {
    // SAFETY: 값만 넘긴다.
    let server = unsafe { ingest_fake_camera(stream as c_int, 60, 40, 64) };
    until(|| {
        camera.receive(Duration::ZERO);
        camera.connected()
    });
    server
}

/// camerad 가 다시 켜지면 옛 버퍼 대신 새 버퍼를 받는다. 새 연결의 번호를 함께 준다.
fn serve_again(camera: &mut Camera, stream: CameraStream, old: u32) -> (*mut Server, u32) {
    // SAFETY: 값만 넘긴다.
    let server = unsafe { ingest_fake_camera(stream as c_int, 60, 40, 64) };
    let (mut frame_id, mut session) = (100, old);
    until(|| {
        frame_id += 1;
        // SAFETY: 서버는 살아 있다.
        unsafe { ingest_fake_camera_send(server, stream as c_int, frame_id, 10) };
        session = camera.receive(Duration::from_millis(20)).map_or(session, |frame| frame.session);
        session != old
    });
    (server, session)
}

fn until(mut done: impl FnMut() -> bool) {
    let start = Instant::now();
    while !done() {
        assert!(start.elapsed() < Duration::from_secs(5), "기다리던 일이 일어나지 않았다");
        thread::sleep(Duration::from_millis(5));
    }
}
