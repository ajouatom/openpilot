use model::{ImpactNotice, ImpactToken, Network, ServerLink, SidebarStatus, Thermal};

use super::{Bench, FRAME_NS, START_NS};
use crate::Service;
use crate::log_capnp::device_state::{NetworkStrength, NetworkType, ThermalStatus};
use crate::log_capnp::panda_state::PandaType;
use crate::log_capnp::selfdrive_state::{AlertSize, AlertStatus};

fn alert(bench: &mut Bench, valid: bool, size: AlertSize, status: AlertStatus) -> bool {
    bench.send_marked(Service::SelfdriveState, valid, |e| {
        let mut m = e.init_selfdrive_state();
        m.set_alert_size(size);
        m.set_alert_status(status);
    });
    bench.next().shell.impact.unwrap().blocked
}

#[test]
fn urgent_or_untrusted_states_block_the_impact_notice() {
    let mut bench = Bench::driving();
    assert_eq!(bench.next().shell.impact, None);
    let notice = ImpactNotice { token: ImpactToken::from("1").unwrap(), ..ImpactNotice::default() };
    bench.builder.inputs_mut().files.impact = Some(notice);
    assert!(bench.next().shell.impact.unwrap().blocked, "주행 상태를 받은 적이 없다");
    for (valid, size, status, blocked) in [
        (true, AlertSize::None, AlertStatus::Normal, false),
        (true, AlertSize::Mid, AlertStatus::UserPrompt, false),
        // 글이 없어 경고로 뜨지 않아도 받은 값대로 막는다.
        (true, AlertSize::Full, AlertStatus::Normal, true),
        (true, AlertSize::Small, AlertStatus::Critical, true),
        (false, AlertSize::None, AlertStatus::Normal, true),
        (true, AlertSize::Small, AlertStatus::Normal, false),
    ] {
        assert_eq!(alert(&mut bench, valid, size, status), blocked, "{valid} {size:?} {status:?}");
    }
    assert!(bench.after(600_000_000).shell.impact.unwrap().blocked, "소식이 끊겼다");
}

fn device(
    bench: &mut Bench,
    network: (NetworkType, NetworkStrength),
    thermal: ThermalStatus,
    ping: u64,
) -> SidebarStatus {
    bench.send(Service::DeviceState, |e| {
        let mut m = e.init_device_state();
        m.set_started(true);
        m.set_network_type(network.0);
        m.set_network_strength(network.1);
        m.set_thermal_status(thermal);
        m.set_last_athena_ping_time(ping);
    });
    bench.next().shell.sidebar
}

#[test]
fn the_sidebar_follows_the_device() {
    use NetworkStrength as Strength;
    let mut bench = Bench::driving();
    let first = device(&mut bench, (NetworkType::None, Strength::Unknown), ThermalStatus::Green, 0);
    assert_eq!(first, SidebarStatus::default());
    let good = device(&mut bench, (NetworkType::Wifi, Strength::Great), ThermalStatus::Yellow, START_NS);
    assert_eq!((good.network, good.signal), (Network::Wifi, 5));
    assert_eq!((good.thermal, good.server), (Thermal::Warm, ServerLink::Online));
    for (kind, network) in [
        (NetworkType::Ethernet, Network::Ethernet),
        (NetworkType::Cell2G, Network::Cell2G),
        (NetworkType::Cell3G, Network::Cell3G),
        (NetworkType::Cell4G, Network::Cell4G),
        (NetworkType::Cell5G, Network::Cell5G),
    ] {
        let poor = device(&mut bench, (kind, Strength::Poor), ThermalStatus::Red, START_NS);
        assert_eq!((poor.network, poor.signal, poor.thermal), (network, 2, Thermal::Hot));
    }
    bench.now_ns = START_NS + 80_000_000_000;
    let lost = device(&mut bench, (NetworkType::None, Strength::Unknown), ThermalStatus::Danger, START_NS);
    assert_eq!((lost.thermal, lost.server), (Thermal::Hot, ServerLink::Lost));
    assert!(lost.panda_missing, "판다가 5초 넘게 조용하다");
}

#[test]
fn an_unknown_panda_is_missing() {
    let mut bench = Bench::driving();
    let missing = |bench: &mut Bench| {
        let network = (NetworkType::None, NetworkStrength::Unknown);
        device(bench, network, ThermalStatus::Green, 0).panda_missing
    };
    assert!(!missing(&mut bench));
    bench.send(Service::PandaStates, |e| e.init_panda_states(1).get(0).set_panda_type(PandaType::Unknown));
    assert!(missing(&mut bench));
    bench.start();
    assert!(!missing(&mut bench));
    bench.send(Service::PandaStates, |e| {
        e.init_panda_states(0);
    });
    assert!(!missing(&mut bench), "빈 소식은 앞의 값을 지우지 않는다");
}

#[test]
fn audio_is_recorded_only_while_driving() {
    let mut bench = Bench::driving();
    bench.builder.inputs_mut().files.record_audio = true;
    bench.after(FRAME_NS);
    let network = (NetworkType::None, NetworkStrength::Unknown);
    assert!(device(&mut bench, network, ThermalStatus::Green, 0).recording_audio);
    bench.send(Service::DeviceState, |e| e.init_device_state().set_started(false));
    assert!(!bench.next().shell.sidebar.recording_audio);
}
