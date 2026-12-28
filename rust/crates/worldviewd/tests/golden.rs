use openpilot_worldviewd::{filter::Filter, stabilize::Stabilizer, Tokens};
use std::{collections::HashMap, io::Read};
// Read NumPy's local ZIP64 DEFLATE entries without a Python runtime.
fn load(path: std::ffi::OsString) -> HashMap<String, Vec<f32>> {
    let file = std::fs::read(path).unwrap();
    let mut p = file.as_slice();
    let mut data = HashMap::new();
    while p.starts_with(b"PK\x03\x04") {
        let word = |i: usize| u16::from_le_bytes(p[i..i + 2].try_into().unwrap()) as usize;
        assert_eq!(word(8), 8);
        let end = 30 + word(26);
        let name = std::str::from_utf8(&p[30..end - 4]).unwrap();
        let size = if word(18) == 65535 {
            u64::from_le_bytes(p[end + 12..end + 20].try_into().unwrap()) as usize
        } else {
            word(18) + 65536 * word(20)
        };
        let body = &p[end + word(28)..];
        let mut raw = vec![];
        flate2::read::DeflateDecoder::new(&body[..size])
            .read_to_end(&mut raw)
            .unwrap();
        assert_eq!(
            crc32fast::hash(&raw),
            u32::from_le_bytes(p[14..18].try_into().unwrap())
        );
        let h = 10 + u16::from_le_bytes([raw[8], raw[9]]) as usize;
        let header = std::str::from_utf8(&raw[10..h]).unwrap();
        let v = &raw[h..];
        if name != "kinds" {
            data.insert(
                name.to_string(),
                if header.contains("<f4") {
                    v.chunks_exact(4)
                        .map(|s| f32::from_le_bytes(s.try_into().unwrap()))
                        .collect()
                } else if header.contains("<i8") {
                    v.chunks_exact(8)
                        .map(|s| i64::from_le_bytes(s.try_into().unwrap()) as f32)
                        .collect()
                } else {
                    assert!(header.contains("|b1"));
                    v.iter().map(|x| *x as f32).collect()
                },
            );
        }
        p = &body[size..];
    }
    data
}
#[test]
#[ignore = "external WV_GOLDEN_NPZ"]
fn reference() {
    let data = load(std::env::var_os("WV_GOLDEN_NPZ").unwrap());
    assert_eq!(data["out_pick"].len(), 960);
    let mut errors = HashMap::new();
    let mut worst = HashMap::new();
    for j in 0..4 {
        let mut st = Stabilizer::default();
        let mut f = Filter::default();
        for i in 0..240 {
            let n = j * 240 + i;
            let get = |name: &str| {
                let v = &data[name];
                let w = v.len() / 960;
                &v[n * w..(n + 1) * w]
            };
            let mut t = Tokens::default();
            t.agent.as_flattened_mut().copy_from_slice(get("in_agent"));
            t.lane.as_flattened_mut().copy_from_slice(get("in_lane"));
            t.element
                .as_flattened_mut()
                .copy_from_slice(get("in_element"));
            t.route.as_flattened_mut().copy_from_slice(get("in_route"));
            t.ego.copy_from_slice(get("in_ego"));
            t.mask = std::array::from_fn(|k| get("in_mask")[k] > 0.);
            let c = st.step(&mut t);
            let plan = f.step(
                &t,
                &c,
                get("in_traj_res"),
                get("in_mode_logits"),
                get("in_costs"),
            );
            let mut check = |key: &str, v: &[f32], tol: f32| {
                let reference = get(&format!("out_{key}"));
                assert_eq!(v.len(), reference.len());
                for (k, (&x, &y)) in v.iter().zip(reference).enumerate() {
                    let err = (x - y).abs();
                    let mx = worst.entry(key.to_owned()).or_insert(0f32);
                    *mx = mx.max(err);
                    if !err.is_finite() || err > tol {
                        let count = errors.entry(key.to_owned()).or_insert(0);
                        if *count < 2 {
                            println!("{j}/{i} {key}[{k}] {x} expected {y}")
                        }
                        *count += 1;
                        break;
                    }
                }
            };
            check("agent", t.agent.as_flattened(), 1e-4);
            check("element", t.element.as_flattened(), 1e-4);
            check("ego", &t.ego, 1e-4);
            check("mask", &t.mask.map(openpilot_worldviewd::b), 0.);
            check("ctx_young", &c.young.map(openpilot_worldviewd::b), 0.);
            macro_rules! ctx{($($name:ident),*)=>{$(check(concat!("ctx_",stringify!($name)),&[c.$name as u32 as f32],0.);)*}}
            ctx!(arrow, clear, color, phase, flash, easing, warn, proceed, hold);
            check("ctx_d", &[c.d], 1e-4);
            check("ctx_scale", &[c.scale], 1e-4);
            check("pick", &[plan.pick as f32], 0.);
            check("accel", &[plan.a], 1e-3);
            check("kappa", &[plan.k], 1e-3);
        }
    }
    println!("960 frames worst={worst:?}");
    assert!(errors.is_empty(), "{errors:?}");
}
