//! camerad ends and the manager starts another: encoderd must not stay alive
//! on the buffers of the first one without recording anything more.
use openpilot_encoderd::{config::Mode, native::runtime, profile::Recording};
use openpilot_msgq::{VisionLayout, VisionMetadata, VisionServer, VisionStream};
use std::time::{Duration, Instant};

const LAYOUT: VisionLayout = VisionLayout {
    width: 64,
    height: 64,
    stride: 64,
    uv_offset: 64 * 64,
    len: 64 * 64 * 3 / 2,
};

fn stream(frames: std::ops::Range<u32>, done: &dyn Fn() -> bool) {
    let server = VisionServer::new("camerad").unwrap();
    // The driver camera alone needs no external codec here.
    let images = server
        .create_stream(VisionStream::Driver, 4, LAYOUT)
        .unwrap();
    server.start_listener().unwrap();
    for frame in frames {
        if done() {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
        let index = frame as usize % images.len();
        images[index]
            .publish(VisionMetadata {
                width: LAYOUT.width,
                height: LAYOUT.height,
                stride: LAYOUT.stride,
                uv_offset: LAYOUT.uv_offset,
                len: LAYOUT.len,
                frame_id: frame,
                timestamp_sof: 1,
                timestamp_eof: 2,
                valid: true,
                received: true,
                index,
                fd: -1,
            })
            .unwrap();
    }
}

#[test]
fn a_new_camerad_ends_the_encoders_of_the_old_one() {
    let prefix = format!("rust-probe-encoderd-{}", std::process::id());
    let root = std::env::temp_dir().join(&prefix);
    let queues = std::path::Path::new("/dev/shm").join(format!("msgq_{prefix}"));
    std::fs::create_dir(&queues).unwrap();
    std::env::set_var("OPENPILOT_PREFIX", &prefix);
    std::env::set_var("PARAMS_ROOT", &root);
    let encoder = std::thread::spawn(|| {
        let recording = Recording {
            road: false,
            wide: false,
            front: false,
            audio: false,
        };
        runtime::run(Mode::Main, recording, 60).unwrap();
    });
    stream(0..100, &|| encoder.is_finished());
    assert!(!encoder.is_finished(), "one camerad keeps the encoders");
    stream(0..250, &|| encoder.is_finished());
    let end = Instant::now() + Duration::from_secs(2);
    while !encoder.is_finished() && Instant::now() < end {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(encoder.is_finished(), "still waiting for the old camerad");
    encoder.join().unwrap();
    std::fs::remove_dir_all(queues).unwrap();
    std::fs::remove_dir_all(root).unwrap();
}
