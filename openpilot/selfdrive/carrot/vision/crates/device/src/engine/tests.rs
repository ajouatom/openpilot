use std::ffi::c_int;
use std::fs;
use std::io::Read;
use std::os::unix::net::UnixStream;
use std::sync::{Arc, mpsc};

use super::*;
use crate::press::testing;

#[repr(C)]
struct Server([u8; 0]);

unsafe extern "C" {
    fn ingest_fake_camera(stream: c_int, width: usize, height: usize, stride: usize) -> *mut Server;
    fn ingest_fake_camera_send(server: *mut Server, stream: c_int, frame_id: u32, shade: u8);
    fn ingest_fake_camera_stop(server: *mut Server);
}

#[test]
fn ignition_is_told_at_once_and_repeated() {
    let now = Instant::now();
    let mut ignition = Ignition { started: now, sent: None };
    assert_eq!(ignition.news(None), None, "판다가 말하기를 기다린다");
    assert_eq!([ignition.news(Some(false)), ignition.news(Some(false))], [Some(false), None]);
    assert_eq!([ignition.news(Some(true)), ignition.news(Some(true))], [Some(true), None]);
    ignition.sent = Some((true, now - Ignition::AGAIN));
    assert_eq!(ignition.news(Some(true)), Some(true));
    let mut alone = Ignition { started: now - Ignition::NO_PANDA, sent: None };
    assert_eq!(alone.news(None), Some(false));
}

/// 받은 묶음을 짧게 적는다. 값만 온 것은 카메라를 기다리는 동안이라 뺀다.
fn read(mut socket: UnixStream, waiting: mpsc::Sender<()>) -> Vec<(char, u32)> {
    let mut out = Vec::new();
    let mut len = [0; 4];
    while socket.read_exact(&mut len).is_ok() {
        let mut bytes = vec![0; u32::from_le_bytes(len) as usize];
        socket.read_exact(&mut bytes).unwrap();
        out.push(match Packet::read(&bytes).unwrap() {
            Packet::Format { width, config, .. } => {
                assert_eq!(config, testing::CONFIG);
                ('f', width.into())
            }
            Packet::Picture { shot, values, unit } => {
                assert_eq!(wire::decode(values).unwrap().0, Device::C3);
                assert_eq!(unit, if shot.key { testing::KEY } else { testing::DELTA });
                (if shot.key { 'k' } else { 'p' }, shot.frame)
            }
            Packet::State(state) => {
                let _ = waiting.send(());
                ('s', state as u32)
            }
            _ => continue,
        });
    }
    out
}

/// 두 번 켜지는 camerad. 두 번째에는 번호가 처음으로 돌아간다. 처음은 기다린다는 말을 듣고 켠다.
fn cameras(orders: &Orders, waiting: mpsc::Receiver<()>) {
    waiting.recv_timeout(Duration::from_secs(10)).unwrap();
    let road = CameraStream::Road as c_int;
    for first in [500, 0] {
        // SAFETY: 값만 넘긴다.
        let server = unsafe { ingest_fake_camera(road, 1928, 1208, 2048) };
        for frame in first..first + 20 {
            thread::sleep(PERIOD);
            // SAFETY: 서버는 살아 있다.
            unsafe { ingest_fake_camera_send(server, road, frame, 90) };
        }
        // SAFETY: 한 번만 멈춘다.
        unsafe { ingest_fake_camera_stop(server) };
        thread::sleep(PERIOD * 4);
    }
    orders.stop();
}

/// 이 crate 의 시험 가운데 메시지 큐를 쓰는 것은 이것뿐이다.
#[test]
fn every_picture_carries_its_values_and_a_new_camera_starts_with_a_key() {
    let name = format!("vision-engine-{}", std::process::id());
    let queues = format!("/dev/shm/msgq_{name}");
    fs::create_dir(&queues).unwrap();
    // SAFETY: 환경을 읽는 다른 시험이 없다.
    unsafe {
        std::env::set_var("OPENPILOT_PREFIX", &name);
        std::env::set_var("PARAMS_ROOT", &queues);
    }
    let (ours, theirs) = UnixStream::pair().unwrap();
    let orders = Arc::new(Orders::default());
    let (outbox, writer) = Outbox::open(&ours, Arc::clone(&orders)).unwrap();
    let mut engine = Engine::open(Subject::Road, Device::C3, Press::new(testing::open), outbox).unwrap();
    let got = thread::scope(|scope| {
        let (tell, waiting) = mpsc::channel();
        let orders = &orders;
        scope.spawn(move || cameras(orders, waiting));
        let reader = scope.spawn(move || read(theirs, tell));
        engine.run(orders);
        drop(engine);
        ours.shutdown(std::net::Shutdown::Both).unwrap();
        reader.join().unwrap()
    });
    writer.join().unwrap();
    let _ = fs::remove_dir_all(&queues);

    let gone = State::NoCamera as u32;
    let told: Vec<_> = got.iter().filter(|(kind, _)| "sfk".contains(*kind)).map(|(kind, _)| *kind).collect();
    assert_eq!(told, ['s', 'f', 's', 'k', 's', 's', 'k'], "{got:?}");
    assert_eq!(got.iter().filter(|one| **one == ('s', gone)).count(), 2);
    let numbers: Vec<_> =
        got.iter().filter(|(kind, _)| "kp".contains(*kind)).map(|(_, number)| *number).collect();
    assert!(numbers.len() > 24 && numbers.windows(2).all(|two| two[1] > two[0]), "{numbers:?}");
    assert_eq!(testing::bench(|bench| (bench.opened.len(), bench.closed)), (2, 2));
}
