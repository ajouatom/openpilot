//! Unified single-ONNX WorldView-LS2 (`wvls2-1`) wire block and local SHM transport.
//!
//! Wire block (`WVU1`, 15,386 B) rides at the end of `INFER_REQ` after the 12 f32 scalars:
//! - `0..4`:   magic `b"WVU1"`
//! - `4..6`:   version `u16 = 1` (LE)
//! - `6..8`:   reserved `u16 = 0`
//! - `8..12`:  body_len `u32 = 15370` (LE)
//! - `12..16`: IEEE CRC32 `u32` over bytes `16..15386`
//! - `16..15064`: FP16 tokens in order `lane(96x56)`, `agent(32x52)`, `element(16x14)`,
//!                `route(16x12)`, `ego(1x68)` (7,524 f16 = 15,048 B)
//! - `15064..15386`: FP16 `wv_mask[161]` (`0x0000` or `0x3C00`, 322 B)
use std::{
    fs, io,
    os::unix::fs::PermissionsExt,
    path::{Path, PathBuf},
};

pub const MAGIC: [u8; 4] = *b"WVU1";
pub const VERSION: u16 = 1;
pub const HEADER_BYTES: usize = 16;
pub const TOKEN_FLOATS: usize = 96 * 56 + 32 * 52 + 16 * 14 + 16 * 12 + 68;
pub const TOKEN_BYTES: usize = TOKEN_FLOATS * 2;
pub const MASK_COUNT: usize = 161;
pub const MASK_BYTES: usize = MASK_COUNT * 2;
pub const BODY_BYTES: usize = TOKEN_BYTES + MASK_BYTES;
pub const BLOCK_BYTES: usize = HEADER_BYTES + BODY_BYTES;

pub const HALF_ZERO: u16 = 0x0000;
pub const HALF_ONE: u16 = 0x3C00;

/// Atomic shared-memory snapshot written by `worldviewd` at 20 Hz for `jetlinkd` and `drivingd`.
pub const SHM_TOKENS_PATH: &str = "/dev/shm/worldview-tokens-v1.bin";
/// Atomic shared-memory report written by `drivingd` at 20 Hz for `worldviewd` publication.
pub const SHM_PLAN_PATH: &str = "/dev/shm/worldview-unified-plan-v1.bin";
/// Maximum age of SHM tokens attached to `INFER_REQ` before falling back to ego-only masked zero.
pub const SHM_TTL_NS: u64 = 150_000_000;
/// Maximum age of SHM tokens used by `drivingd` safety filtering after a round-trip.
pub const FILTER_TTL_NS: u64 = 250_000_000;

pub const INPUT_SHAPES: [(&str, &[usize]); 6] = [
    ("wv_lane", &[1, 96, 56]),
    ("wv_agent", &[1, 32, 52]),
    ("wv_element", &[1, 16, 14]),
    ("wv_route", &[1, 16, 12]),
    ("wv_ego", &[1, 1, 68]),
    ("wv_mask", &[1, 161]),
];

pub const OUTPUT_WIDTHS: [(&str, usize); 6] = [
    ("wv_traj", 1152),
    ("wv_mode_logits", 24),
    ("wv_costs", 192),
    ("wv_intent", 6),
    ("wv_stop_reason", 6),
    ("wv_ctrl", 408),
];

pub const NOO_AUX_WIDTH: usize = 17;

pub fn is_worldview_input(name: &str) -> bool {
    INPUT_SHAPES.iter().any(|(k, _)| *k == name)
}

pub fn is_worldview_output(name: &str) -> bool {
    OUTPUT_WIDTHS.iter().any(|(k, _)| *k == name)
}

fn word(x: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([x[i], x[i + 1], x[i + 2], x[i + 3]])
}

fn half(x: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([x[i], x[i + 1]])
}

fn finite_halves(bytes: &[u8]) -> bool {
    bytes.chunks_exact(2).all(|h| h[1] & 0x7c != 0x7c)
}

/// Pack normalized FP16 token words and boolean masks into a sealed `WVU1` block.
/// Returns `None` if any token half is NaN or infinite.
pub fn pack_block(
    tokens_f16: &[u16; TOKEN_FLOATS],
    mask: &[bool; MASK_COUNT],
) -> Option<[u8; BLOCK_BYTES]> {
    let mut out = [0u8; BLOCK_BYTES];
    out[0..4].copy_from_slice(&MAGIC);
    out[4..6].copy_from_slice(&VERSION.to_le_bytes());
    out[6..8].copy_from_slice(&0u16.to_le_bytes());
    out[8..12].copy_from_slice(&(BODY_BYTES as u32).to_le_bytes());
    let mut at = HEADER_BYTES;
    for &h in tokens_f16 {
        if h & 0x7c00 == 0x7c00 {
            return None;
        }
        out[at..at + 2].copy_from_slice(&h.to_le_bytes());
        at += 2;
    }
    for &m in mask {
        let h = if m { HALF_ONE } else { HALF_ZERO };
        out[at..at + 2].copy_from_slice(&h.to_le_bytes());
        at += 2;
    }
    debug_assert_eq!(at, BLOCK_BYTES);
    let crc = crc32fast::hash(&out[HEADER_BYTES..]);
    out[12..16].copy_from_slice(&crc.to_le_bytes());
    Some(out)
}

/// Valid ego-only masked zero block (`mask[160] = 1.0`, all other masks and tokens `0.0`),
/// used during warmup or whenever `worldviewd` tokens are stale/absent.
pub fn zero_block() -> [u8; BLOCK_BYTES] {
    static ZERO: std::sync::LazyLock<[u8; BLOCK_BYTES]> = std::sync::LazyLock::new(|| {
        let tokens = [0u16; TOKEN_FLOATS];
        let mut mask = [false; MASK_COUNT];
        mask[160] = true;
        pack_block(&tokens, &mask).expect("valid zero WVU1 block")
    });
    *ZERO
}

/// Validate a 15,386-byte `WVU1` wire block strictly.
pub fn validate_block(block: &[u8]) -> bool {
    if block.len() != BLOCK_BYTES
        || block[0..4] != MAGIC
        || half(block, 4) != VERSION
        || half(block, 6) != 0
        || word(block, 8) != BODY_BYTES as u32
    {
        return false;
    }
    if crc32fast::hash(&block[HEADER_BYTES..]) != word(block, 12) {
        return false;
    }
    if !finite_halves(&block[HEADER_BYTES..HEADER_BYTES + TOKEN_BYTES]) {
        return false;
    }
    block[HEADER_BYTES + TOKEN_BYTES..]
        .chunks_exact(2)
        .all(|c| {
            let v = u16::from_le_bytes([c[0], c[1]]);
            v == HALF_ZERO || v == HALF_ONE
        })
}

/// Fixed binary layout for `/dev/shm/worldview-tokens-v1.bin`:
/// - `0..4`:   magic `b"WVS1"`
/// - `4..8`:   version `u32 = 1`
/// - `8..16`:  `stamp_ns: u64` (monotonic write time)
/// - `16..24`: `obs_time_ns: u64` (observation capture time)
/// - `24..28`: `frame_id: u32`
/// - `28..32`: `[align, flash_phase, n_lanes, n_agents]`
/// - `32..36`: `[n_elements, channel, 0, 0]`
/// - `36..44`: `map_hash: u64`
/// - `44..48`: `link_row: i32`
/// - `48..15434`: `wvu1: [u8; 15386]`
/// - `15434..`: optional opaque `payload` (`Tokens + Context` for `drivingd` safety filter)
/// - last 4 B: IEEE CRC32 over everything preceding it.
const SNAP_MAGIC: [u8; 4] = *b"WVS1";
const SNAP_VER: u32 = 1;
const SNAP_HEAD: usize = 48;
pub const SNAP_MIN_BYTES: usize = SNAP_HEAD + BLOCK_BYTES + 4;

#[derive(Clone, Debug)]
pub struct TokenMeta {
    pub stamp_ns: u64,
    pub obs_time_ns: u64,
    pub frame_id: u32,
    pub align: u8,
    pub flash_phase: u8,
    pub n_lanes: u8,
    pub n_agents: u8,
    pub n_elements: u8,
    pub channel: u8,
    pub map_hash: u64,
    pub link_row: i32,
}

fn atomic_write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let tmp = PathBuf::from(format!("{}.{}.tmp", path.display(), std::process::id()));
    fs::write(&tmp, bytes)?;
    fs::set_permissions(&tmp, fs::Permissions::from_mode(0o600))?;
    fs::rename(&tmp, path)
}

pub fn write_token_snapshot(
    path: &Path,
    meta: &TokenMeta,
    wvu1: &[u8; BLOCK_BYTES],
    extra: &[u8],
) -> io::Result<()> {
    let mut buf = Vec::with_capacity(SNAP_HEAD + BLOCK_BYTES + extra.len() + 4);
    buf.extend_from_slice(&SNAP_MAGIC);
    buf.extend_from_slice(&SNAP_VER.to_le_bytes());
    buf.extend_from_slice(&meta.stamp_ns.to_le_bytes());
    buf.extend_from_slice(&meta.obs_time_ns.to_le_bytes());
    buf.extend_from_slice(&meta.frame_id.to_le_bytes());
    buf.extend_from_slice(&[meta.align, meta.flash_phase, meta.n_lanes, meta.n_agents]);
    buf.extend_from_slice(&[meta.n_elements, meta.channel, 0, 0]);
    buf.extend_from_slice(&meta.map_hash.to_le_bytes());
    buf.extend_from_slice(&meta.link_row.to_le_bytes());
    debug_assert_eq!(buf.len(), SNAP_HEAD);
    buf.extend_from_slice(wvu1);
    buf.extend_from_slice(extra);
    let crc = crc32fast::hash(&buf);
    buf.extend_from_slice(&crc.to_le_bytes());
    atomic_write(path, &buf)
}

/// Read the raw snapshot, validating envelope CRC32, `WVU1` block, and freshness.
pub fn read_token_snapshot(
    path: &Path,
    now_ns: u64,
    ttl_ns: u64,
) -> Option<(TokenMeta, [u8; BLOCK_BYTES], Vec<u8>)> {
    let data = fs::read(path).ok()?;
    if data.len() < SNAP_MIN_BYTES || data[0..4] != SNAP_MAGIC || word(&data, 4) != SNAP_VER {
        return None;
    }
    let body_end = data.len() - 4;
    if crc32fast::hash(&data[..body_end]) != word(&data, body_end) {
        return None;
    }
    let stamp_ns = u64::from_le_bytes(data[8..16].try_into().ok()?);
    let age = now_ns.saturating_sub(stamp_ns);
    if stamp_ns == 0 || age > ttl_ns {
        return None;
    }
    let block_slice = &data[SNAP_HEAD..SNAP_HEAD + BLOCK_BYTES];
    if !validate_block(block_slice) {
        return None;
    }
    let mut wvu1 = [0u8; BLOCK_BYTES];
    wvu1.copy_from_slice(block_slice);
    let meta = TokenMeta {
        stamp_ns,
        obs_time_ns: u64::from_le_bytes(data[16..24].try_into().ok()?),
        frame_id: word(&data, 24),
        align: data[28],
        flash_phase: data[29],
        n_lanes: data[30],
        n_agents: data[31],
        n_elements: data[32],
        channel: data[33] & 1,
        map_hash: u64::from_le_bytes(data[36..44].try_into().ok()?),
        link_row: i32::from_le_bytes(data[44..48].try_into().ok()?),
    };
    let extra = data[SNAP_HEAD + BLOCK_BYTES..body_end].to_vec();
    Some((meta, wvu1, extra))
}

/// Return a fresh `WVU1` block from `worldviewd` SHM, or `None` if missing/stale/corrupt.
pub fn latest_wvu1(now_ns: u64) -> Option<[u8; BLOCK_BYTES]> {
    read_token_snapshot(Path::new(SHM_TOKENS_PATH), now_ns, SHM_TTL_NS).map(|(_, block, _)| block)
}

/// Fast path for tests/tools: return fresh `WVU1` block from SHM, or `zero_block()` if missing/stale.
pub fn latest_wvu1_or_zero(now_ns: u64) -> [u8; BLOCK_BYTES] {
    latest_wvu1(now_ns).unwrap_or_else(zero_block)
}

/// Compact report written by `drivingd` after running unified `WorldView-LS2` safety filtering,
/// consumed by `worldviewd` (the sole publisher of `worldViewState`/`worldViewPlan`).
const PLAN_MAGIC: [u8; 4] = *b"WVP1";
const PLAN_VER: u32 = 1;
const PLAN_REASON_LEN: usize = 32;
pub const PLAN_BYTES: usize = 4 + 4 + 8 + 8 + 4 + 4 + 12 + 8 + 16 * 12 + PLAN_REASON_LEN + 4;

#[derive(Clone, Debug, PartialEq)]
pub struct UnifiedPlanReport {
    pub stamp_ns: u64,
    pub capture_ns: u64,
    pub frame_id: u32,
    pub infer_us: u32,
    pub valid: bool,
    pub active_lat: bool,
    pub active_lon: bool,
    pub active_lane_change: bool,
    pub safety_blocked: bool,
    pub backend_code: u8,
    pub best_mode: u8,
    pub intent: u8,
    pub stop_reason: u8,
    pub align: u8,
    pub flash_phase: u8,
    pub direct_control: bool,
    pub desired_accel: f32,
    pub desired_curvature: f32,
    pub traj: [[f32; 3]; 16],
    pub reject_reason: String,
}

pub fn write_plan_report(path: &Path, report: &UnifiedPlanReport) -> io::Result<()> {
    let mut buf = Vec::with_capacity(PLAN_BYTES);
    buf.extend_from_slice(&PLAN_MAGIC);
    buf.extend_from_slice(&PLAN_VER.to_le_bytes());
    buf.extend_from_slice(&report.stamp_ns.to_le_bytes());
    buf.extend_from_slice(&report.capture_ns.to_le_bytes());
    buf.extend_from_slice(&report.frame_id.to_le_bytes());
    buf.extend_from_slice(&report.infer_us.to_le_bytes());
    buf.extend_from_slice(&[
        u8::from(report.valid),
        u8::from(report.active_lat),
        u8::from(report.active_lon),
        u8::from(report.active_lane_change),
        u8::from(report.safety_blocked),
        report.backend_code,
        report.best_mode,
        report.intent,
        report.stop_reason,
        report.align,
        report.flash_phase,
        u8::from(report.direct_control),
    ]);
    buf.extend_from_slice(&report.desired_accel.to_le_bytes());
    buf.extend_from_slice(&report.desired_curvature.to_le_bytes());
    for p in &report.traj {
        for v in p {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    let mut reason = [0u8; PLAN_REASON_LEN];
    let bytes = report.reject_reason.as_bytes();
    let n = bytes.len().min(PLAN_REASON_LEN);
    reason[..n].copy_from_slice(&bytes[..n]);
    buf.extend_from_slice(&reason);
    let crc = crc32fast::hash(&buf);
    buf.extend_from_slice(&crc.to_le_bytes());
    debug_assert_eq!(buf.len(), PLAN_BYTES);
    atomic_write(path, &buf)
}

pub fn read_plan_report(path: &Path, now_ns: u64, ttl_ns: u64) -> Option<UnifiedPlanReport> {
    let data = fs::read(path).ok()?;
    if data.len() != PLAN_BYTES || data[0..4] != PLAN_MAGIC || word(&data, 4) != PLAN_VER {
        return None;
    }
    let body_end = PLAN_BYTES - 4;
    if crc32fast::hash(&data[..body_end]) != word(&data, body_end) {
        return None;
    }
    let stamp_ns = u64::from_le_bytes(data[8..16].try_into().ok()?);
    if stamp_ns == 0 || now_ns.saturating_sub(stamp_ns) > ttl_ns {
        return None;
    }
    let desired_accel = f32::from_le_bytes(data[44..48].try_into().ok()?);
    let desired_curvature = f32::from_le_bytes(data[48..52].try_into().ok()?);
    if !desired_accel.is_finite() || !desired_curvature.is_finite() {
        return None;
    }
    let mut traj = [[0.0f32; 3]; 16];
    let mut off = 52;
    for row in &mut traj {
        for slot in row.iter_mut() {
            let v = f32::from_le_bytes(data[off..off + 4].try_into().ok()?);
            if !v.is_finite() {
                return None;
            }
            *slot = v;
            off += 4;
        }
    }
    let reason_raw = &data[off..off + PLAN_REASON_LEN];
    let end = reason_raw
        .iter()
        .position(|&b| b == 0)
        .unwrap_or(PLAN_REASON_LEN);
    let reject_reason = std::str::from_utf8(&reason_raw[..end]).ok()?.to_owned();
    Some(UnifiedPlanReport {
        stamp_ns,
        capture_ns: u64::from_le_bytes(data[16..24].try_into().ok()?),
        frame_id: word(&data, 24),
        infer_us: word(&data, 28),
        valid: data[32] != 0,
        active_lat: data[33] != 0,
        active_lon: data[34] != 0,
        active_lane_change: data[35] != 0,
        safety_blocked: data[36] != 0,
        backend_code: data[37],
        best_mode: data[38],
        intent: data[39],
        stop_reason: data[40],
        align: data[41],
        flash_phase: data[42],
        direct_control: data[43] != 0,
        desired_accel,
        desired_curvature,
        traj,
        reject_reason,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wvu1_block_pack_validate_and_reject_corrupt() {
        let z = zero_block();
        assert_eq!(z.len(), 15_386);
        assert!(validate_block(&z));
        assert_eq!(&z[0..4], b"WVU1");
        assert_eq!(u16::from_le_bytes([z[4], z[5]]), 1);
        assert_eq!(u32::from_le_bytes([z[8], z[9], z[10], z[11]]), 15_370);
        // Ego mask (index 160) is 1.0 (0x3C00), all others 0.0.
        assert_eq!(half(&z, HEADER_BYTES + TOKEN_BYTES + 160 * 2), HALF_ONE);
        assert_eq!(half(&z, HEADER_BYTES + TOKEN_BYTES), HALF_ZERO);

        // Corrupt CRC rejected.
        let mut bad = z;
        bad[16] ^= 1;
        assert!(!validate_block(&bad));

        // NaN token rejected by pack_block and validate_block.
        let mut toks = [0u16; TOKEN_FLOATS];
        toks[5] = 0x7e00;
        let mask = [false; MASK_COUNT];
        assert!(pack_block(&toks, &mask).is_none());

        let mut bad_nan = z;
        bad_nan[16..18].copy_from_slice(&0x7e00u16.to_le_bytes());
        let crc = crc32fast::hash(&bad_nan[HEADER_BYTES..]);
        bad_nan[12..16].copy_from_slice(&crc.to_le_bytes());
        assert!(!validate_block(&bad_nan));

        // Non-binary mask (0.5 = 0x3800) rejected.
        let mut bad_mask = z;
        bad_mask[HEADER_BYTES + TOKEN_BYTES..HEADER_BYTES + TOKEN_BYTES + 2]
            .copy_from_slice(&0x3800u16.to_le_bytes());
        let crc = crc32fast::hash(&bad_mask[HEADER_BYTES..]);
        bad_mask[12..16].copy_from_slice(&crc.to_le_bytes());
        assert!(!validate_block(&bad_mask));
    }

    #[test]
    fn shm_snapshot_and_plan_report_roundtrip_and_ttl() {
        let dir = tempfile::tempdir().unwrap();
        let tok_path = dir.path().join("tokens.bin");
        let meta = TokenMeta {
            stamp_ns: 1_000_000_000,
            obs_time_ns: 990_000_000,
            frame_id: 42,
            align: 1,
            flash_phase: 2,
            n_lanes: 4,
            n_agents: 2,
            n_elements: 1,
            channel: 1,
            map_hash: 0x1234_5678,
            link_row: 99,
        };
        let block = zero_block();
        write_token_snapshot(&tok_path, &meta, &block, b"extra").unwrap();
        let (m, b, e) = read_token_snapshot(&tok_path, 1_100_000_000, SHM_TTL_NS).unwrap();
        assert_eq!(m.frame_id, 42);
        assert_eq!(m.channel, 1);
        assert_eq!(m.link_row, 99);
        assert_eq!(b, block);
        assert_eq!(e, b"extra");
        assert!(read_token_snapshot(&tok_path, 1_200_000_000, SHM_TTL_NS).is_none());

        let plan_path = dir.path().join("plan.bin");
        let rep = UnifiedPlanReport {
            stamp_ns: 2_000_000_000,
            capture_ns: 1_980_000_000,
            frame_id: 55,
            infer_us: 28_500,
            valid: true,
            active_lat: true,
            active_lon: true,
            active_lane_change: true,
            safety_blocked: false,
            backend_code: 1,
            best_mode: 4,
            intent: 1,
            stop_reason: 0,
            align: 1,
            flash_phase: 3,
            direct_control: true,
            desired_accel: 0.7,
            desired_curvature: 0.012,
            traj: [[1.0, 0.2, 10.0]; 16],
            reject_reason: "".into(),
        };
        write_plan_report(&plan_path, &rep).unwrap();
        let got = read_plan_report(&plan_path, 2_050_000_000, SHM_TTL_NS).unwrap();
        assert_eq!(got, rep);
        assert!(read_plan_report(&plan_path, 2_200_000_000, SHM_TTL_NS).is_none());
    }

    #[test]
    fn latest_wvu1_returns_none_when_stale_or_absent() {
        let missing = Path::new("/tmp/nonexistent-wvu1-snapshot-test.bin");
        assert!(read_token_snapshot(missing, 1_000_000_000, SHM_TTL_NS).is_none());
    }

    #[test]
    fn matches_python_wvu1_request_and_spec_vectors() {
        let Ok(dir) = std::env::var("WVU1_VECTORS_DIR") else {
            return;
        };
        let root = Path::new(&dir);
        let spec_bytes = fs::read(root.join("wvu1_model_spec.json")).unwrap();
        let spec = crate::model_spec::ModelSpec::parse(&spec_bytes).unwrap();
        assert!(spec.worldview());
        assert!(spec.stateful());
        assert!(!spec.navigation());
        assert_eq!(spec.packed_count(crate::wire::Version::V3).unwrap(), 12);
        assert_eq!(spec.output_count().unwrap(), 20_257);

        // Partial WVU1 contract must be rejected.
        let mut partial_in = spec.clone();
        partial_in.input_shapes.remove("wv_ego");
        assert!(partial_in.validate().is_err());
        let mut partial_out = spec.clone();
        partial_out.output_slices.remove("wv_ctrl");
        assert!(partial_out.validate().is_err());

        // Validate both synthetic and golden 408,658-byte INFER_REQ payloads.
        let reqs = fs::read(root.join("wvu1_req_vector.bin")).unwrap();
        assert_eq!(reqs.len(), 2 * 408_658);
        for idx in 0..2 {
            let req = &reqs[idx * 408_658..(idx + 1) * 408_658];
            let block = &req[393_272..408_658];
            assert!(validate_block(block), "vector {idx} block invalid");
            // Re-pack tokens + masks from body and verify byte-exact equality.
            let mut tokens = [0u16; TOKEN_FLOATS];
            for (i, slot) in tokens.iter_mut().enumerate() {
                let o = HEADER_BYTES + i * 2;
                *slot = u16::from_le_bytes([block[o], block[o + 1]]);
            }
            let mut mask = [false; MASK_COUNT];
            for (i, slot) in mask.iter_mut().enumerate() {
                let o = HEADER_BYTES + TOKEN_BYTES + i * 2;
                *slot = u16::from_le_bytes([block[o], block[o + 1]]) == HALF_ONE;
            }
            let repacked = pack_block(&tokens, &mask).unwrap();
            assert_eq!(repacked.as_slice(), block, "vector {idx} repack mismatch");
        }
    }
}
