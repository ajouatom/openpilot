use super::*;
use openpilot_jetlink::{
    contract::Identity,
    owner::{Backend, Server},
    runtime::{FrameInput, Runtime},
    session_contract::SessionContract,
    transition::ControlState,
    wire::Version,
    Deadline,
};
use rustix::thread::{sched_getaffinity, sched_getcpu, CpuSet};
use std::{
    sync::{atomic::Ordering, mpsc},
    time::{Duration, Instant},
};

#[derive(Clone, Copy)]
pub(super) struct Trace {
    pub started: Instant,
    pub ended: Instant,
    pub mask: CpuSet,
    pub cpu: usize,
    pub policy: libc::c_int,
}

pub(super) fn current_policy() -> libc::c_int {
    // SAFETY: pid 0 queries only this thread.
    unsafe { libc::sched_getscheduler(0) }
}

fn with_camera(luma: u8, test: impl FnOnce(&Image)) {
    let (width, height, stride) = (1928, 1208, 2048);
    let uv_offset = stride * 1216;
    let len = uv_offset + stride * 608;
    let mut pixels = vec![128; len];
    pixels[..uv_offset].fill(luma);
    let layout = VisionMetadata {
        width,
        height,
        stride,
        uv_offset,
        len,
        frame_id: 1,
        timestamp_sof: 0,
        timestamp_eof: 0,
        valid: true,
        received: true,
        index: 0,
        fd: -1,
    };
    Image::with_test_pixels(layout, &pixels, test);
}

#[test]
fn dual_worker_preserves_gpu_prefix_and_clears_invalid_roi() {
    with_camera(90, |road| {
        let mut prep = WorldViewCamPrep::new(road.len(), 0);
        let mode = WorldViewMode::DualWideV2;
        let mut frame = prep.allocate(mode, 983_044);
        frame.warped[..WARPED_BYTES].fill(31);
        for rpy in [Some([0.; 3]), None] {
            frame.capture(road, None, rpy);
            prep.warp(mode, &mut frame).unwrap();
            assert!(frame.extra.pixels.is_empty());
            let (gpu, roi) = frame.warped.split_at(WARPED_BYTES);
            assert!(gpu.iter().all(|&v| v == 31));
            if rpy.is_some() {
                assert_eq!(roi[0], 86);
                assert_eq!(roi[ROI_BYTES - 4..], [1, 0, 0, 0]);
            } else {
                assert!(roi.iter().all(|&v| v == 0));
            }
        }
    });
}

struct Peer(SessionContract);

impl Backend for Peer {
    fn connect(&mut self) -> Result<Identity, Error> {
        Ok(Identity::new())
    }
    fn session_contract(&self) -> &SessionContract {
        &self.0
    }
    fn infer(
        &mut self,
        _: u32,
        pixels: &[u8],
        _: &[f32],
        _: Deadline,
        _: bool,
    ) -> Result<Vec<f32>, Error> {
        if self.0.spec.worldview_mode() == WorldViewMode::DualWideV2 {
            assert_eq!(pixels.len(), 983_044);
            assert_eq!(&pixels[pixels.len() - 4..], &[1, 0, 0, 0]);
            assert_eq!(pixels[WARPED_BYTES], 86);
        } else {
            assert_eq!(pixels.len(), 3_219_888);
            let plane = 518 * 1036;
            assert_eq!(pixels[plane / 2 + 518], 86);
            assert_eq!(pixels[3 * plane + plane / 2 + 518], 191);
        }
        Ok(vec![0.; self.0.output_count()?])
    }
    fn dead(&self) -> bool {
        false
    }
    fn close(&mut self) {}
}

struct Timed {
    prep: WorldViewCamPrep,
    samples: mpsc::Sender<(Duration, Option<[Trace; 2]>)>,
}

impl CameraWorker for Timed {
    type Frame = CameraFrame;

    fn allocate(&self, mode: WorldViewMode, len: usize) -> CameraFrame {
        self.prep.allocate(mode, len)
    }
    fn warp(&mut self, mode: WorldViewMode, frame: &mut CameraFrame) -> Result<(), Error> {
        assert_eq!(thread::current().name(), Some("jetlink-rpc"));
        assert!(!sched_getaffinity(None).unwrap().is_set(7));
        // Dual runs only on this thread. Native also spawns a wide thread.
        assert_eq!(
            current_policy() & !libc::SCHED_RESET_ON_FORK,
            libc::SCHED_OTHER
        );
        let start = Instant::now();
        self.prep.warp(mode, frame)?;
        let native = &self.prep.native;
        let traces = native
            .road
            .trace
            .zip(native.wide.trace)
            .map(|(a, b)| [a, b]);
        self.samples.send((start.elapsed(), traces)).unwrap();
        Ok(())
    }
}

fn measure(spec: &[u8], road: &Image, wide: &Image) {
    const WARMUP: usize = 5;
    const FRAMES: usize = WARMUP + 50;
    let session =
        SessionContract::parse(serde_json::from_slice(spec).unwrap(), Version::V3).unwrap();
    let mode = session.spec.worldview_mode();
    let native = matches!(mode, WorldViewMode::NativeRgbV3 { .. });
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("owner.sock");
    let server = Server::spawn(Peer(session), &path).unwrap();
    let until = Instant::now() + Duration::from_secs(10);
    while !server.ready.load(Ordering::Acquire) {
        assert!(Instant::now() < until, "{}", server.error.lock().unwrap());
        thread::sleep(Duration::from_millis(1));
    }
    let (samples, rx) = mpsc::channel();
    let prep = WorldViewCamPrep::new(road.len(), wide.len());
    let mut runtime = Runtime::with_camera_worker(&path, Timed { prep, samples }).unwrap();
    for _ in 0..3 {
        runtime.count_native_output();
    }
    let mut pointers = None;
    let mut begin = Vec::new();
    let mut stages = Vec::new();
    // Keep shadowing even if SpeedGate qualifies the peer. Probe without
    // resubmitting once the last image has been handed off.
    while stages.len() < FRAMES {
        assert!(Instant::now() < until, "{}", runtime.detail);
        let frame = begin.len() + 1;
        let input = FrameInput {
            controls: ControlState {
                join_allowed: false,
                warm_join: false,
            },
            frame: frame as u32,
            source_sof: 0,
            prepare_only: false,
            camera_ready: frame <= FRAMES,
            desire: [0.; 8],
            traffic: [1., 0.],
            action: [0.; 2],
            navigation: [0.; 47],
            turn: Default::default(),
            host_parallax_tail: None,
        };
        let mut submitted = false;
        let start = Instant::now();
        runtime.begin(input, |actual, camera| {
            assert_eq!(actual, mode);
            // A new yaw every frame also exercises the expensive LUT rebuild.
            let rpy = Some([0.02, -0.03, 0.04 + frame as f64 * 0.0001]);
            camera.capture(road, native.then_some(wide), rpy);
            let ptrs = (
                camera.main.pixels.as_ptr(),
                camera.extra.pixels.as_ptr(),
                camera.warped.as_ptr(),
            );
            assert_eq!(*pointers.get_or_insert(ptrs), ptrs);
            submitted = true;
            Ok(())
        });
        if submitted {
            begin.push(start.elapsed());
        }
        assert!(!runtime.awaiting_frame());
        runtime.finish(None);
        assert!(runtime.detail.is_empty(), "{}", runtime.detail);
        if let Some([warp, ..]) = runtime.frame_stages_ms() {
            stages.push(warp);
        }
        thread::sleep(Duration::from_micros(200));
    }
    assert_eq!(begin.len(), FRAMES);
    let mut parallel = 0;
    let mut worker = Vec::new();
    for (duration, traces) in rx.try_iter() {
        worker.push(duration);
        if native {
            let [road, wide] = traces.unwrap();
            for trace in [road, wide] {
                assert_eq!(trace.policy & !libc::SCHED_RESET_ON_FORK, libc::SCHED_OTHER);
            }
            assert_eq!(road.mask, wide.mask);
            assert!(!road.mask.is_set(7) && road.mask.count() >= 2);
            if worker.len() == 1 {
                eprintln!(
                    "road/wide mask {:?}, CPUs {}/{}",
                    road.mask, road.cpu, wide.cpu
                );
            }
            if road.cpu != wide.cpu && road.started < wide.ended && wide.started < road.ended {
                parallel += 1;
            }
        }
    }
    assert_eq!(worker.len(), FRAMES);
    assert!(!native || parallel > 0);
    let stats = |mut v: Vec<f64>| {
        v.sort_by(f64::total_cmp);
        [v[24], v[47], v[49]]
    };
    let times = |d: &[Duration]| {
        stats(
            d[WARMUP..]
                .iter()
                .map(|t| t.as_secs_f64() * 1000.)
                .collect(),
        )
    };
    let blocking = times(&begin);
    eprintln!("{mode:?} parallel {parallel}/{FRAMES}, cold begin {:?}, p50/p95/max ms: begin {blocking:.3?}, worker {:.3?}, stages.warp {:.3?}", begin[0], times(&worker), stats(stages[WARMUP..].to_vec()));
    assert!(blocking[1] <= 2.0);
}

// Requires two additional schedulable CPUs and optimized camera kernels.
#[test]
#[ignore = "run release test under taskset -c 7"]
fn pinned_frame_thread_hands_off_dual_and_ultra() {
    assert_eq!(sched_getaffinity(None).unwrap().count(), 1);
    assert_eq!(sched_getcpu(), 7);
    with_camera(90, |road| {
        with_camera(180, |wide| {
            measure(
                include_bytes!("../../../jetlink/data/dream_v3_0_dual_widefov.json"),
                road,
                wide,
            );
            measure(
                include_bytes!("../../../jetlink/data/native_v4_ultra_e2e_v2.json"),
                road,
                wide,
            );
        })
    });
    assert_eq!(sched_getcpu(), 7);
}
