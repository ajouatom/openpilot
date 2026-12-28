//! `enable_webrtc` of joongyu01/carrot-wip-dev (673719d9): the native web owns
//! its camera encoder, so the one for the other web stays off while it runs.
use openpilot_manager_catalog::{catalog, Error, GpsPaths, ImportConfig, Parameters, State};

struct Vision(bool);
impl Parameters for Vision {
    fn get_bool(&mut self, key: &str) -> Result<bool, Error> {
        Ok(key == "CarrotVisionEnabled" && self.0)
    }
    fn get_int(&mut self, _key: &str) -> Result<i32, Error> {
        Ok(0)
    }
    fn get_bool_default(&mut self, _key: &str) -> Result<bool, Error> {
        Ok(false)
    }
    fn put_bool(&mut self, _key: &str, _value: bool) -> Result<(), Error> {
        Ok(())
    }
    fn is_set(&mut self, _key: &str) -> bool {
        false
    }
}
struct NativeWeb(bool);
impl GpsPaths for NativeWeb {
    fn exists(&mut self, path: &str) -> bool {
        path == "/dev/shm/carrot_web_native" && self.0
    }
}

#[test]
fn the_other_webs_video_stops_only_while_the_native_web_runs() {
    let entries = catalog(ImportConfig {
        pc: false,
        tici: true,
        webcam: false,
        carrot_web_external: true,
        darwin: false,
        bodyteleop_available: false,
        comma_connect: false,
    });
    for name in ["carrot_vision_encoderd", "carrot_webrtcd"] {
        let entry = entries.iter().find(|entry| entry.name == name).unwrap();
        let runs = |vision, native| {
            let state = State {
                started: true,
                not_car: false,
            };
            entry
                .predicate
                .evaluate(state, &mut Vision(vision), &mut NativeWeb(native))
                .unwrap()
        };
        assert!(runs(true, false), "{name}");
        assert!(!runs(true, true) && !runs(false, false), "{name}");
    }
}
