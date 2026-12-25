//! 프로그램을 띄워 로컬 msgq · VisionIPC 와 소켓으로 끝까지 돌려 본다. PC 에는 압축 칩이 없어 값만 온다.

use std::ffi::c_int;
use std::fs;
use std::io::{Read, Write};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::PathBuf;
use std::process::{Child, Command, ExitStatus};
use std::thread;
use std::time::{Duration, Instant};

use ingest::CameraStream;
use model::Device;
use wire::packet::{Order, Packet, State};

#[repr(C)]
struct Server([u8; 0]);

unsafe extern "C" {
    fn ingest_fake_camera(stream: c_int, width: usize, height: usize, stride: usize) -> *mut Server;
    fn ingest_fake_camera_send(server: *mut Server, stream: c_int, frame_id: u32, shade: u8);
    fn ingest_fake_camera_stop(server: *mut Server);
}

/// 받은 묶음에서 시험이 보는 것.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Got {
    Values(u32),
    State(State),
    Ignition(bool),
}

/// 이 시험만의 메시지 큐와 설정이 놓이는 폴더.
struct Place {
    name: String,
    queues: PathBuf,
    folder: PathBuf,
}

impl Place {
    fn new() -> Self {
        let name = format!("vision-test-{}", std::process::id());
        let queues = PathBuf::from(format!("/dev/shm/msgq_{name}"));
        let folder = std::env::temp_dir().join(&name);
        fs::create_dir(&queues).unwrap();
        fs::create_dir(&folder).unwrap();
        // SAFETY: 시험이 하나뿐이고 아직 스레드를 만들지 않았다.
        unsafe { std::env::set_var("OPENPILOT_PREFIX", &name) };
        Self { name, queues, folder }
    }
}

impl Drop for Place {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.queues);
        let _ = fs::remove_dir_all(&self.folder);
    }
}

/// 띄운 프로그램과 서버 쪽 소켓.
struct Program {
    child: Child,
    socket: UnixStream,
}

impl Program {
    fn start(place: &Place, camera: &str) -> Self {
        let path = place.folder.join(format!("{camera}.sock"));
        let listener = UnixListener::bind(&path).unwrap();
        let child = Command::new(env!("CARGO_BIN_EXE_carrot-vision"))
            .args(["--device", "c4", "--camera", camera, "--socket"])
            .arg(&path)
            .env("OPENPILOT_PREFIX", &place.name)
            .env("PARAMS_ROOT", &place.folder)
            .spawn()
            .unwrap();
        let (socket, _) = listener.accept().unwrap();
        socket.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        Self { child, socket }
    }

    fn read(&mut self) -> Got {
        let mut len = [0; 4];
        self.socket.read_exact(&mut len).unwrap();
        let mut bytes = vec![0; u32::from_le_bytes(len) as usize];
        self.socket.read_exact(&mut bytes).unwrap();
        match Packet::read(&bytes).unwrap() {
            Packet::Values { shot, values } => {
                assert_eq!(wire::decode(values).unwrap().0, Device::C4);
                Got::Values(shot.frame)
            }
            Packet::State(state) => Got::State(state),
            Packet::Ignition(on) => Got::Ignition(on),
            other => panic!("압축기 없이 나올 수 없다: {other:?}"),
        }
    }

    fn until(&mut self, wanted: Got) -> Vec<Got> {
        let start = Instant::now();
        let mut before = Vec::new();
        loop {
            assert!(start.elapsed() < Duration::from_secs(8), "{wanted:?} 대신 {before:?}");
            match self.read() {
                got if got == wanted => return before,
                got => before.push(got),
            }
        }
    }

    /// 이어서 오는 값 `count`개의 번호.
    fn numbers(&mut self, count: usize) -> Vec<u32> {
        (0..count)
            .map(|_| match self.read() {
                Got::Values(number) => number,
                other => panic!("{other:?}"),
            })
            .collect()
    }

    fn end(mut self) -> ExitStatus {
        let start = Instant::now();
        loop {
            if let Some(status) = self.child.try_wait().unwrap() {
                return status;
            }
            if start.elapsed() > Duration::from_secs(2) {
                self.child.kill().unwrap();
                panic!("끝나지 않는다");
            }
            thread::sleep(Duration::from_millis(5));
        }
    }
}

/// `seconds` 동안 20 Hz 로 도로 영상을 낸다.
fn camera(first: u32, seconds: f32) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        let road = CameraStream::Road as c_int;
        // SAFETY: 값만 넘긴다.
        let server = unsafe { ingest_fake_camera(road, 1344, 760, 1408) };
        for frame in 0..(seconds * 20.0) as u32 {
            // SAFETY: 서버는 살아 있다.
            unsafe { ingest_fake_camera_send(server, road, first + frame, 90) };
            thread::sleep(Duration::from_millis(50));
        }
        // SAFETY: 한 번만 멈춘다.
        unsafe { ingest_fake_camera_stop(server) };
    })
}

// 환경 변수를 함께 쓰므로 시험을 하나로 둔다.
#[test]
fn the_program_lives_through_everything_but_a_closed_socket() {
    let place = Place::new();
    road(&place);
    driver(&place);
}

fn road(place: &Place) {
    let mut program = Program::start(place, "road");
    let start = Instant::now();
    program.until(Got::State(State::NoCamera));
    let alone = program.numbers(20);
    assert!(alone.windows(2).all(|two| two[1] == two[0] + 1), "{alone:?}");
    let spent = start.elapsed().as_secs_f32();
    assert!((0.8..1.6).contains(&spent), "20 Hz 가 아니다: {spent}");

    let first = camera(70_000, 1.5);
    program.until(Got::State(State::NoEncoder));
    let seen = program.numbers(20);
    assert!(seen[0] > alone[19] && seen.windows(2).all(|two| two[1] > two[0]), "{seen:?}");
    first.join().unwrap();
    program.until(Got::State(State::NoCamera));
    // camerad 가 다시 켜져 번호가 처음으로 돌아가도 이어진다.
    let second = camera(0, 1.0);
    program.until(Got::State(State::NoEncoder));
    assert!(program.numbers(1)[0] > seen[19]);
    second.join().unwrap();

    // 읽지 않는 동안에도 돌고, 다시 읽으면 번호가 커진다.
    program.socket.write_all(&Order::KeyFrame.write()).unwrap();
    program.socket.write_all(&Order::Bitrate(900_000).write()).unwrap();
    thread::sleep(Duration::from_millis(500));
    program.until(Got::State(State::NoCamera));
    program.numbers(5);

    // SAFETY: 방금 띄운 자식에게 끝내라고 한다.
    unsafe { libc::kill(program.child.id() as c_int, libc::SIGTERM) };
    assert!(program.end().success());
}

fn driver(place: &Place) {
    let mut program = Program::start(place, "driver");
    let start = Instant::now();
    let before = program.until(Got::Ignition(false));
    assert_eq!(before, [Got::State(State::NoCamera)], "카메라를 기다린다");
    assert!(start.elapsed() >= Duration::from_millis(400), "판다를 기다리지 않았다");
    assert_eq!(program.until(Got::Ignition(false)), []);
    assert!(start.elapsed() < Duration::from_secs(2));
    // 서버가 죽으면 소켓이 닫힌다.
    program.socket.shutdown(std::net::Shutdown::Both).unwrap();
    assert!(program.end().success());
}
