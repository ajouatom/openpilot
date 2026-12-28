//! 설정속도를 올리고 내리는 동안 글자를 굽고 늘어놓는 데 든 시간을 남긴다. `CARROT_TEST_IMAGES`가 있을 때만 잰다.

#[allow(dead_code)] // 카메라 그림은 쓰지 않는다
mod driving;

use std::fmt::Write;
use std::path::Path;
use std::time::Instant;

use components::{Eye, Layers};
use driving::drive;
use model::Device;
use replay::studio::{Library, Studio};

/// 속도 하나에 머무는 화면 수. 바뀐 빛이 가라앉고도 남는다.
const STAY: u32 = 14;

#[test]
fn raising_the_set_speed_is_measured() {
    let Ok(folder) = std::env::var("CARROT_TEST_IMAGES") else { return };
    let library = Library::open(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets"))).unwrap();
    let mut out = String::from("화면\t때\t가운데값(us)\t95%(us)\t가장 김(us)\t그리기 호출\n");
    for device in [Device::C3, Device::C4] {
        let mut studio = Studio::new(&library, None, device, "ko").unwrap();
        let mut stage = library.stage(device).unwrap();
        let (mut still, mut moving, mut frame) = (Vec::new(), Vec::new(), 0);
        let mut calls = [0; 2];
        for kph in (30..=119).chain((30..119).rev()) {
            for step in 0..STAY {
                let mut now = drive(false, false);
                now.car.set_speed_kph = Some(kph as f32);
                studio.compose(&now, f64::from(frame) * 0.05, Some(Eye::Road), Layers::default());
                let start = Instant::now();
                stage.prepare(studio.scene(), library.fonts());
                let spent = start.elapsed().as_secs_f64() * 1e6;
                assert_eq!(stage.missing(), 0);
                if frame > 60 {
                    let most = &mut calls[usize::from(step < 9)];
                    *most = stage.calls().max(*most);
                    if step < 9 { &mut moving } else { &mut still }.push(spent);
                }
                frame += 1;
            }
        }
        for (i, (name, mut spent)) in [("그대로", still), ("바뀌는 동안", moving)].into_iter().enumerate()
        {
            spent.sort_by(f64::total_cmp);
            let at = |k: f64| spent[((spent.len() - 1) as f64 * k) as usize];
            let (half, most, worst, calls) = (at(0.5), at(0.95), at(1.0), calls[i]);
            writeln!(out, "{device:?}\t{name}\t{half:.0}\t{most:.0}\t{worst:.0}\t{calls}").unwrap();
        }
    }
    std::fs::write(Path::new(&folder).join("set-speed.txt"), out).unwrap();
}
