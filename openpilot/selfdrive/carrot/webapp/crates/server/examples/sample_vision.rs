//! Stands in for the device's `carrot-vision` on a PC: the same arguments and packets,
//! with an H.264 file instead of a camera. The road server starts it like the real one.
//!
//! It works in the folder `vision` of its working directory:
//!
//!   road.h264, driver.h264   the pictures, 20 a second, without B-frames, repeated
//!   road.values              optional, for each picture a length (u32) and its values;
//!                            a made-up drive without it
//!   no-camera, no-encoder    while the file exists
//!   mute                     says nothing at all
//!   ignition                 the car is on
//!   damage                   the number of pictures to damage
//!   <camera>.pid, <camera>.orders   written here
#[cfg(target_os = "linux")]
fn main() -> std::io::Result<()> {
    sample::run()
}

#[cfg(not(target_os = "linux"))]
fn main() {
    panic!("sample_vision requires Linux");
}

#[cfg(target_os = "linux")]
mod sample {
    use model::{Calibration, ControlState, Device, Lead, Line, Point3, RoadSensor, UiSnapshot};
    use rustix::time::{ClockId, clock_gettime};
    use std::{
        fs::{self, OpenOptions},
        io::{self, Read, Write},
        os::unix::net::UnixStream,
        path::Path,
        process,
        sync::atomic::{AtomicBool, Ordering},
        thread,
        time::Duration,
    };
    use wire::packet::{Order, Packet, Shot, State};

    const RATE: f64 = 20.;

    static KEY: AtomicBool = AtomicBool::new(false);

    #[derive(Default)]
    struct Picture {
        config: Vec<u8>,
        data: Vec<u8>,
        key: bool,
    }

    pub fn run() -> io::Result<()> {
        let args: Vec<_> = std::env::args().skip(1).collect();
        let option = |name: &str| {
            let at = args.iter().position(|arg| arg == name)?;
            args.get(at + 1).cloned()
        };
        let socket = option("--socket").expect("--socket");
        let camera = option("--camera").expect("--camera");
        let road = camera == "road";
        let dir = Path::new("vision");
        let present = |name: &str| dir.join(name).exists();
        fs::write(dir.join(format!("{camera}.pid")), process::id().to_string())?;
        let mut stream = UnixStream::connect(socket)?;
        listen(stream.try_clone()?, dir.join(format!("{camera}.orders")));

        let pictures = pictures(&fs::read(dir.join(format!("{camera}.h264")))?);
        let first = pictures.first().expect("a picture");
        let (width, height) = size(&first.config);
        let values = fs::read(dir.join("road.values")).map(|bytes| recorded(&bytes));
        let mut out = Vec::new();
        let mut send = |packet: Packet| {
            packet.write(&mut out);
            stream.write_all(&out)
        };
        let mut told = None;
        let mut formatted = false;
        // Each picture needs the one before it, so a gap or an order skips to a key.
        let mut skip = true;
        let mut at = 0;
        let mut frame = clock() as u32;
        loop {
            frame += 1;
            thread::sleep(Duration::from_secs_f64(
                (f64::from(frame) - clock()).max(0.) / RATE,
            ));
            if present("mute") {
                skip = true;
                continue;
            }
            let ignition = present("ignition");
            let second = f64::from(frame) % RATE == 0.;
            if !road && (second || told.is_none_or(|(_, on)| on != ignition)) {
                send(Packet::Ignition(ignition))?;
            }
            let state = if present("no-camera") {
                State::NoCamera
            } else if present("no-encoder") {
                State::NoEncoder
            } else {
                State::Ready
            };
            if second || told != Some((state, ignition)) {
                send(Packet::State(state))?;
                told = Some((state, ignition));
            }
            at += 1;
            let mut shot = Shot {
                frame,
                ..Shot::default()
            };
            let mut bytes = Vec::new();
            if road {
                match &values {
                    Ok(values) => bytes.clone_from(&values[at % values.len()]),
                    Err(_) => wire::encode(Device::C3, &drive(frame), &mut bytes),
                }
            }
            if state != State::Ready {
                skip = true;
                if road {
                    send(Packet::Values {
                        shot,
                        values: &bytes,
                    })?;
                }
                continue;
            }
            if KEY.swap(false, Ordering::Relaxed) || skip {
                while !pictures[at % pictures.len()].key {
                    at += 1;
                }
                skip = false;
            }
            let picture = &pictures[at % pictures.len()];
            if !formatted {
                send(Packet::Format {
                    width,
                    height,
                    config: &first.config,
                })?;
                formatted = true;
            }
            let mut unit = picture.data.clone();
            let damage = dir.join("damage");
            if let Some(left) = fs::read_to_string(&damage)
                .ok()
                .and_then(|text| text.trim().parse::<u32>().ok())
                .filter(|&left| left > 0)
            {
                fs::write(&damage, (left - 1).to_string())?;
                for (i, byte) in unit.iter_mut().enumerate().skip(8) {
                    *byte = 0x55 ^ (i as u8 & 0x2a);
                }
            }
            shot.key = picture.key;
            send(Packet::Picture {
                shot,
                values: &bytes,
                unit: &unit,
            })?;
        }
    }

    /// Scene numbers go on after a restart, as the camera's own do.
    fn clock() -> f64 {
        let now = clock_gettime(ClockId::Boottime);
        (now.tv_sec as f64 + now.tv_nsec as f64 / 1e9) * RATE
    }

    fn listen(mut stream: UnixStream, log: std::path::PathBuf) {
        thread::spawn(move || {
            let mut log = OpenOptions::new().create(true).append(true).open(log)?;
            let mut bytes = [0; Order::LEN];
            while stream.read_exact(&mut bytes).is_ok() {
                match Order::read(bytes).expect("an order") {
                    Order::KeyFrame => {
                        KEY.store(true, Ordering::Relaxed);
                        writeln!(log, "key")?;
                    }
                    Order::Bitrate(bits) => writeln!(log, "{bits}")?,
                }
            }
            // The web is gone.
            process::exit(0);
            #[allow(unreachable_code)]
            io::Result::Ok(())
        });
    }

    fn pictures(bytes: &[u8]) -> Vec<Picture> {
        let mut starts: Vec<_> = (0..bytes.len().saturating_sub(3))
            .filter(|&i| bytes[i..i + 3] == [0, 0, 1])
            .collect();
        starts.push(bytes.len());
        let mut pictures = vec![Picture::default()];
        for ends in starts.windows(2) {
            let (start, end) = (ends[0] + 3, ends[1]);
            // The fourth byte of a long start code belongs to nobody.
            let unit = &bytes[start..end];
            let unit = &unit[..unit.iter().rposition(|&b| b != 0).map_or(0, |i| i + 1)];
            let Some(kind) = unit.first().map(|head| head & 31) else {
                continue;
            };
            let slice = matches!(kind, 1 | 5);
            let last = pictures.last_mut().expect("a picture");
            let begins = !slice || unit.get(1).is_some_and(|byte| byte & 0x80 != 0);
            if begins && !last.data.is_empty() {
                pictures.push(Picture::default());
            }
            let last = pictures.last_mut().expect("a picture");
            let part = match kind {
                7 | 8 => &mut last.config,
                1 | 5 => &mut last.data,
                _ => continue,
            };
            last.key |= kind == 5;
            part.extend([0, 0, 0, 1]);
            part.extend(unit);
        }
        pictures.retain(|picture| !picture.data.is_empty());
        assert!(pictures[0].key && !pictures[0].config.is_empty());
        pictures
    }

    fn recorded(bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut rest = bytes;
        let mut values = Vec::new();
        while let Some((len, tail)) = rest.split_first_chunk() {
            let (one, tail) = tail.split_at(u32::from_le_bytes(*len) as usize);
            values.push(one.to_vec());
            rest = tail;
        }
        values
    }

    /// The device tells the size of its camera. Here a file beside the pictures does.
    fn size(config: &[u8]) -> (u16, u16) {
        let text = fs::read_to_string("vision/size").unwrap_or_default();
        let mut sides = text.split_whitespace().flat_map(str::parse);
        match (sides.next(), sides.next()) {
            (Some(width), Some(height)) => (width, height),
            _ => panic!("vision/size, for {} bytes of configuration", config.len()),
        }
    }

    /// A gentle road that bends, with a vehicle ahead.
    fn drive(frame: u32) -> UiSnapshot {
        let phase = f64::from(frame % 1200) / 1200. * std::f64::consts::TAU;
        let bend = (phase * 2.).sin() as f32 * 0.0012;
        let speed = 80. + 20. * phase.sin() as f32;
        let line = |side: f32, height: f32| -> Line {
            (0..33)
                .map(|i| {
                    let x = 192. * (i as f32 / 32.).powi(2);
                    Point3 {
                        x,
                        y: side + bend * x * x,
                        z: height,
                    }
                })
                .collect()
        };
        let mut scene = UiSnapshot::default();
        scene.drive.started = true;
        scene.drive.ignition = true;
        scene.drive.engaged = true;
        scene.drive.engageable = true;
        scene.drive.state = ControlState::Engaged;
        scene.drive.lat_active = true;
        scene.drive.long_active = true;
        scene.car.speed_kph = speed;
        scene.car.v_ego_mps = speed / 3.6;
        scene.car.set_speed_kph = Some(90.);
        scene.car.gear.push('D');
        scene.car.gap = Some(2);
        scene.car.blinker.left = frame % 600 < 60;
        scene.road.path = line(0., 1.22);
        scene.road.lanes = [-5.4, -1.8, 1.8, 5.4].map(|side| line(side, 1.22));
        scene.road.lane_probs = [0.4, 0.95, 0.95, 0.4];
        scene.road.lane_show = scene.road.lane_probs;
        scene.road.edges = [-7.5, 7.5].map(|side| line(side, 1.22));
        scene.road.edge_stds = [0.2; 2];
        scene.road.edge_show = [0.8; 2];
        let distance = 45. + 10. * phase.cos() as f32;
        scene.road.lead = Some(Lead {
            distance,
            lateral: bend * distance * distance,
            relative_speed: Some(-0.5),
            speed: Some(speed / 3.6 - 0.5),
            ..Lead::default()
        });
        scene.road.calibration = Calibration {
            rpy: Some([0.; 3]),
            wide_from_device: Some([0.; 3]),
        };
        scene.vehicle.road_sensor = RoadSensor::Ox03c10;
        scene
    }
}
