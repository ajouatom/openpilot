//! Shared HDA1 scope used by the fingerprint, manager and CCNC renderer.

pub const CLUSTER_RX: u32 = 1 << 20;
pub const SERVICE: &str = "ccncMap";
pub const FAILURE_MARKER: &str = "/dev/shm/ccnc_mapd.failed";

pub fn position_mode_uses_map(mode: i32) -> bool {
    matches!(mode, 0 | 1)
}

pub fn hda1_cluster(flags: u32, ext_flags: u32, longitudinal: bool) -> bool {
    const HDA2: u32 = 1;
    const CAMERA_SCC: u32 = 1 << 3;
    const CANFD: u32 = 1 << 13;
    flags & (CANFD | CAMERA_SCC | HDA2) == (CANFD | CAMERA_SCC)
        && ext_flags & CLUSTER_RX != 0
        && longitudinal
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ClusterSupport {
    pub camera_scc: bool,
    pub hda1: bool,
}

pub fn cluster_support(
    cp: openpilot_cereal::car_capnp::car_params::Reader<'_>,
) -> Option<ClusterSupport> {
    let brand = cp.get_brand().ok()?.to_str().ok()?;
    if brand.is_empty() {
        return None;
    }
    const CANFD_CAMERA_SCC: u32 = (1 << 13) | (1 << 3);
    let flags = cp.get_flags();
    let longitudinal = cp.get_openpilot_longitudinal_control();
    Some(ClusterSupport {
        camera_scc: brand == "hyundai"
            && longitudinal
            && flags & CANFD_CAMERA_SCC == CANFD_CAMERA_SCC,
        hda1: brand == "hyundai" && hda1_cluster(flags, cp.get_ext_flags(), longitudinal),
    })
}

pub fn cluster_support_from_bytes(bytes: &[u8]) -> Option<ClusterSupport> {
    let message = capnp::serialize::read_message_from_flat_slice(
        &mut &bytes[..],
        capnp::message::ReaderOptions::new(),
    )
    .ok()?;
    cluster_support(message.get_root().ok()?)
}
