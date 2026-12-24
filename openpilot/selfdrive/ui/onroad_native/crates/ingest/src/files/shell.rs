//! 충격 안내와 B1/S3 장치처럼 화면 겉에 놓이는 것의 상태 파일.

use std::path::Path;

use model::{BridgeLink, ImpactNotice, ImpactToken};

use super::{Params, Status, age, text};

pub(super) const BRIDGE_MAX_BYTES: u64 = 256;
/// 이만큼 소식이 없으면 끊긴 것으로 본다(초).
const BRIDGE_MAX_AGE: f64 = 2.0;

/// `impact_dashcam.py` `handle_touch`. 이름이 없는 안내에는 답할 수 없어 없는 것으로 친다.
pub(super) fn impact(notice: &mut Status, params: &Params) -> Option<ImpactNotice> {
    let token = ImpactToken::from(text(notice.read()?, "token")).ok().filter(|token| !token.is_empty())?;
    Some(ImpactNotice { token, rebooting: params.flag("ImpactDashcamReboot"), blocked: false })
}

/// `b1_badge.py` `status`. `now`는 파일을 읽은 뒤에 잰다.
pub(super) fn bridge(enrolled: &Path, status: &mut Status, now: impl Fn() -> f64) -> Option<BridgeLink> {
    enrolled.is_file().then(|| {
        status
            .read()
            .filter(|record| age(record, "time", now()).is_some_and(|age| age < BRIDGE_MAX_AGE))
            .and_then(|record| bridge_link(text(record, "state")))
            .unwrap_or(BridgeLink::Offline)
    })
}

fn bridge_link(state: &str) -> Option<BridgeLink> {
    Some(match state {
        "updating" => BridgeLink::Updating,
        "offline" => BridgeLink::Offline,
        "auth" => BridgeLink::Auth,
        "missing" => BridgeLink::Missing,
        "ready" => BridgeLink::Ready,
        "waiting" => BridgeLink::Waiting,
        "sending" => BridgeLink::Sending,
        "driver_override" => BridgeLink::DriverOverride,
        "error" => BridgeLink::Error,
        _ => return None,
    })
}

pub(super) fn cluster_connected(params: &Params) -> bool {
    params.flag("ClusterHudConnected")
}

/// `layouts/main.py` · `mici/layouts/main.py`. 클러스터가 도로를 맡고, 여기에도 보이라고 하지 않았다.
pub(super) fn hide_road(params: &Params) -> bool {
    cluster_connected(params) && params.int("ShowCameraWithCluster") != Some(1)
}

#[cfg(test)]
mod tests {
    use std::fs;

    use super::super::STATUS_MAX_BYTES;
    use super::super::testing::Folder;
    use super::*;

    #[test]
    fn a_notice_needs_a_name() {
        let folder = Folder::new("impact");
        let params = Params::at(&folder.0);
        let mut notice = Status::new(params.path("ImpactDashcamNotice"), STATUS_MAX_BYTES);
        let mut read = || impact(&mut notice, &params);
        assert_eq!(read(), None);
        for broken in ["", "[]", "{", "{}", r#"{"token":5}"#, r#"{"token":""}"#] {
            folder.write("ImpactDashcamNotice", broken);
            assert_eq!(read(), None, "{broken}");
        }
        let long = format!(r#"{{"token":"{}"}}"#, "9".repeat(33));
        folder.write("ImpactDashcamNotice", long);
        assert_eq!(read(), None);
        folder.write("ImpactDashcamNotice", r#"{"token":"123456","created":1.5,"details":{"aEgo":-4.0}}"#);
        let notice = read().unwrap();
        assert_eq!((notice.token.as_str(), notice.rebooting), ("123456", false));
        folder.write("ImpactDashcamReboot", "1");
        assert!(read().unwrap().rebooting);
    }

    #[test]
    fn a_silent_bridge_is_offline() {
        let folder = Folder::new("bridge");
        let (enrolled, status) = (folder.0.join("enrolled"), folder.0.join("status"));
        let mut record = Status::new(status.clone(), BRIDGE_MAX_BYTES);
        let mut read = |now| bridge(&enrolled, &mut record, || now);
        fs::write(&status, r#"{"time":10.0,"state":"ready"}"#).unwrap();
        assert_eq!(read(10.0), None, "등록하지 않았다");
        fs::write(&enrolled, "").unwrap();
        assert_eq!(read(11.9), Some(BridgeLink::Ready));
        assert_eq!(read(12.0), Some(BridgeLink::Offline));
        assert_eq!(read(9.9), Some(BridgeLink::Offline));
        for unknown in [r#"{"time":10.0,"state":"new"}"#, r#"{"state":"ready"}"#, "{"] {
            fs::write(&status, unknown).unwrap();
            assert_eq!(read(10.0), Some(BridgeLink::Offline), "{unknown}");
        }
    }

    #[test]
    fn the_road_hides_only_while_the_cluster_shows_it() {
        let folder = Folder::new("cluster");
        let params = Params::at(&folder.0);
        assert!(!hide_road(&params));
        folder.write("ClusterHudConnected", "1");
        assert!(hide_road(&params));
        folder.write("ShowCameraWithCluster", "1");
        assert!(!hide_road(&params));
        assert!(cluster_connected(&params), "도로를 보여도 이어진 것은 이어진 것이다");
        folder.write("ShowCameraWithCluster", "0");
        assert!(hide_road(&params));
    }
}
