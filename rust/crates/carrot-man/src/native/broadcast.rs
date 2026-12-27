use super::{
    bus::Inputs,
    config::Config,
    parameters::{Write, Writes},
};
use crate::{owner::Owner, Error};
use openpilot_params::Params;
use std::{
    net::{Ipv4Addr, SocketAddr, ToSocketAddrs, UdpSocket},
    sync::mpsc,
};

pub fn local_ip(destination: Ipv4Addr) -> Option<Ipv4Addr> {
    let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0)).ok()?;
    socket.connect((destination, 80)).ok()?;
    match socket.local_addr().ok()?.ip() {
        std::net::IpAddr::V4(ip) => Some(ip),
        std::net::IpAddr::V6(_) => None,
    }
}
fn broadcast_ip(local: Option<Ipv4Addr>) -> Ipv4Addr {
    let Ok(interfaces) = nix::ifaddrs::getifaddrs() else {
        return Ipv4Addr::BROADCAST;
    };
    let mut interfaces: Vec<_> = interfaces
        .filter(|i| {
            i.address
                .as_ref()
                .and_then(|a| a.as_sockaddr_in())
                .is_some_and(|a| !a.ip().is_loopback())
        })
        .collect();
    interfaces.sort_by_key(|i| {
        i.address
            .as_ref()
            .and_then(|a| a.as_sockaddr_in())
            .map(|a| a.ip())
            != local
    });
    for interface in interfaces {
        if let Some(broadcast) = interface
            .broadcast
            .as_ref()
            .and_then(|a| a.as_sockaddr_in())
        {
            return broadcast.ip();
        }
        if let (Some(address), Some(mask)) = (
            interface.address.as_ref().and_then(|a| a.as_sockaddr_in()),
            interface.netmask.as_ref().and_then(|a| a.as_sockaddr_in()),
        ) {
            return Ipv4Addr::from(u32::from(address.ip()) | !u32::from(mask.ip()));
        }
    }
    Ipv4Addr::BROADCAST
}

/// One notice for the worker, which sets the payload's "ip".
struct Notice {
    payload: serde_json::Value,
    remote: Option<SocketAddr>,
}
struct Sent {
    local: Option<Ipv4Addr>,
    remote: bool,
    result: std::io::Result<()>,
}

pub struct Broadcast {
    work: mpsc::SyncSender<Notice>,
    results: mpsc::Receiver<Sent>,
    next: f64,
    last_error_log: f64,
}
impl Broadcast {
    pub fn new(config: &Config) -> Result<Self, Error> {
        let socket = UdpSocket::bind((Ipv4Addr::UNSPECIFIED, 0))?;
        socket.set_broadcast(true)?;
        let (bind, port) = (config.bind, config.broadcast_port);
        Self::start(move |notice| deliver(&socket, bind, port, notice))
    }
    /// The name lookup, the address list and send_to can each wait on a dead
    /// link without end, so they run apart from the tick that publishes
    /// carrotMan. The worker is never joined: a waiting one must not hold up
    /// the exit.
    fn start(mut deliver: impl FnMut(Notice) -> Sent + Send + 'static) -> Result<Self, Error> {
        let (work, notices) = mpsc::sync_channel(1);
        let (sent, results) = mpsc::channel();
        std::thread::Builder::new()
            .name("carrot-notice".into())
            .spawn(move || {
                while let Ok(notice) = notices.recv() {
                    if sent.send(deliver(notice)).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self {
            work,
            results,
            next: 0.,
            last_error_log: 0.,
        })
    }
    pub fn send(
        &mut self,
        owner: &mut Owner,
        inputs: &Inputs,
        params: &Params,
        writes: &Writes,
        config: &Config,
        now: f64,
    ) -> Result<(), Error> {
        while let Ok(sent) = self.results.try_recv() {
            self.collect(sent, owner, params, writes, now);
        }
        if now < self.next {
            return Ok(());
        }
        let remote = owner.peers.selected();
        self.next = now + if remote.is_some() { 0.2 } else { 1. };
        match message(owner, inputs, params, config) {
            // Full: the link still holds an earlier notice, so this one is dropped.
            Ok(payload) => drop(self.work.try_send(Notice { payload, remote })),
            Err(error) => {
                super::diagnostics::queue_exception(params, writes, "tmux_send");
                eprintln!("carrot_man broadcast error: {error}");
            }
        }
        Ok(())
    }
    /// What the worker did with a notice, applied on the owner's thread.
    fn collect(
        &mut self,
        sent: Sent,
        owner: &mut Owner,
        params: &Params,
        writes: &Writes,
        now: f64,
    ) {
        if let Some(local) = sent.local {
            owner.ip_address = local.to_string();
            save_address(owner, writes);
        }
        match sent.result {
            Ok(()) => {
                if !sent.remote && !owner.route.navd_active {
                    owner.route.points.clear();
                    owner.route.active = false;
                }
            }
            Err(error) if matches!(error.raw_os_error(), Some(100 | 101 | 113)) => {
                owner
                    .peers
                    .clear_fallback(crate::ingress::peers::Fallback::Udp);
                owner.ip_address = "0.0.0.0".into();
                save_address(owner, writes);
                self.next = now + 5.;
                if now - self.last_error_log >= 30. {
                    eprintln!("carrot_man broadcast skipped: {error}");
                    self.last_error_log = now;
                }
            }
            Err(error) => {
                super::diagnostics::queue_exception(params, writes, "tmux_send");
                eprintln!("carrot_man broadcast error: {error}");
            }
        }
    }
}

/// An error on the tick costs a second of carrotMan, so a dead writer is only logged.
fn save_address(owner: &Owner, writes: &Writes) {
    if let Err(error) = writes.send(Write::Network(owner.ip_address.clone())) {
        eprintln!("carrot_man address not saved: {error}");
    }
}

fn deliver(socket: &UdpSocket, bind: Ipv4Addr, port: u16, mut notice: Notice) -> Sent {
    let local = if !bind.is_unspecified() {
        Some(bind)
    } else if std::path::Path::new("/TICI").is_file() {
        nix::unistd::gethostname().ok().and_then(|name| {
            name.to_str()
                .and_then(|name| (name, 0).to_socket_addrs().ok())
                .and_then(|mut addresses| {
                    addresses.find_map(|a| {
                        if let std::net::IpAddr::V4(ip) = a.ip() {
                            Some(ip)
                        } else {
                            None
                        }
                    })
                })
        })
    } else {
        local_ip(Ipv4Addr::new(8, 8, 8, 8))
    };
    let result = local
        .ok_or_else(|| std::io::Error::from_raw_os_error(101))
        .and_then(|local| {
            let target = if let Some(remote) = notice.remote {
                remote.ip()
            } else if !bind.is_unspecified() {
                std::net::IpAddr::V4(bind)
            } else {
                std::net::IpAddr::V4(broadcast_ip(Some(local)))
            };
            notice.payload["ip"] = local.to_string().into();
            socket.send_to(
                notice.payload.to_string().as_bytes(),
                SocketAddr::new(target, port),
            )?;
            Ok(())
        });
    Sent {
        local,
        remote: notice.remote.is_some(),
        result,
    }
}

fn message(
    owner: &Owner,
    inputs: &Inputs,
    params: &Params,
    config: &Config,
) -> Result<serde_json::Value, Error> {
    let onroad = params.get_bool("IsOnroad")?;
    let car = inputs.car.as_ref().filter(|_| onroad);
    let v_ego = car.map_or(0., |c| (c.v_ego_cluster * 3.6 + 0.5).trunc());
    let version = params
        .get("Version")?
        .map(|b| String::from_utf8_lossy(&b).into_owned());
    Ok(
        serde_json::json!({"Carrot2":version,"IsOnroad":onroad,"CarrotRouteActive":owner.route.active,"ip":owner.ip_address,"port":config.udp_port,"navi_debug":0,"navi_http_port":config.http_port,
        "log_carrot":car.map_or("",|c|c.log_carrot.as_str()),"v_cruise_kph":car.map_or(0.,|c|c.v_cruise),"carcruiseSpeed":car.map_or(0.,|c|c.cruise_speed*3.6),"v_ego_kph":v_ego,"tbt_dist":owner.serv.nav.x_turn_distance,"sdi_dist":owner.serv.nav.speed_distance,
        "active":onroad&&inputs.selfdrive_active,"xState":if onroad{inputs.x_state}else{0},"trafficState":if onroad{inputs.traffic_state}else{0}}),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ingress::peers::Fallback;
    use std::time::Duration;

    struct Bench {
        owner: Owner,
        inputs: Inputs,
        params: Params,
        writes: Writes,
        config: Config,
        _root: tempfile::TempDir,
    }
    impl Bench {
        fn new(broadcast_port: u16) -> Self {
            let root = tempfile::tempdir().unwrap();
            let path = root.path().to_owned();
            let config = Config {
                params_root: Some(path.join("params")),
                memory_root: path.join("memory"),
                prefix: "d".into(),
                bind: Ipv4Addr::LOCALHOST,
                udp_port: 7706,
                tcp_port: 0,
                http_port: 7713,
                route_port: 0,
                kisa_port: 0,
                command_port: 0,
                broadcast_port,
                geos_library: None,
                data_root: path.clone(),
                repo_root: path.clone(),
                web_settings: path,
            };
            let settings = serde_json::from_value(serde_json::json!({"bump_speed":0.,"bump_time":0.,"bump_end_distance":0.,"control_end":0.,"rear_hold_distance":0.,"control_mode":0,"vehicle_can_control":0,"school_control":false,"camera_control_mode":0,"safety_factor":0.,"deceleration":0.,"countdown_mode":0,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":0.,"is_metric":true,"road_limit_offset":0.,"curve_factor":0.,"language":"en"})).unwrap();
            Self {
                owner: Owner::new(settings),
                inputs: Inputs {
                    car: None,
                    selfdrive_alive: false,
                    distance_traveled: 0.,
                    selfdrive_active: false,
                    model: Default::default(),
                    model_usable: false,
                    model_stamp: 0,
                    gps: Default::default(),
                    v2: None,
                    v2_alive: false,
                    navd_route: None,
                    instruction: None,
                    x_state: 0,
                    traffic_state: 0,
                    network_connected: false,
                    lane_change_wait: 0,
                },
                params: super::super::parameters::open(&config).unwrap(),
                writes: Writes::new(&config).unwrap(),
                config,
                _root: root,
            }
        }
        fn send(&mut self, broadcast: &mut Broadcast, now: f64) {
            broadcast
                .send(
                    &mut self.owner,
                    &self.inputs,
                    &self.params,
                    &self.writes,
                    &self.config,
                    now,
                )
                .unwrap();
        }
    }

    /// Drive 6c: a send_to that never returned held carrotMan for 201 s.
    #[test]
    fn a_notice_that_waits_on_the_link_does_not_hold_the_tick() {
        let (release, held) = mpsc::channel::<()>();
        let (done, ticked) = mpsc::channel();
        std::thread::spawn(move || {
            let mut bench = Bench::new(0);
            let mut broadcast = Broadcast::start(move |notice| {
                let _ = held.recv();
                Sent {
                    local: Some(Ipv4Addr::new(10, 0, 0, 7)),
                    remote: notice.remote.is_some(),
                    result: Ok(()),
                }
            })
            .unwrap();
            for tick in 0..4025 {
                bench.send(&mut broadcast, 1. + f64::from(tick) * 0.05);
            }
            done.send((bench, broadcast)).unwrap();
        });
        let (mut bench, mut broadcast) = ticked
            .recv_timeout(Duration::from_secs(20))
            .expect("the tick waits for the link");
        assert_eq!(bench.owner.ip_address, "0.0.0.0");
        // The link is back: the held notice's result reaches the owner.
        drop(release);
        for _ in 0..200 {
            bench.send(&mut broadcast, 300.);
            if bench.owner.ip_address == "10.0.0.7" {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        panic!("no result after the link came back");
    }

    #[test]
    fn notices_keep_their_content_period_and_answer_to_a_dead_network() {
        let phone = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)).unwrap();
        phone
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut bench = Bench::new(phone.local_addr().unwrap().port());
        let mut broadcast = Broadcast::new(&bench.config).unwrap();
        let receive = || {
            let mut bytes = [0; 4096];
            let length = phone.recv(&mut bytes).unwrap();
            serde_json::from_slice::<serde_json::Value>(&bytes[..length]).unwrap()
        };
        bench.send(&mut broadcast, 10.);
        let notice = receive();
        assert_eq!(notice["ip"], "127.0.0.1");
        assert_eq!(notice["port"], 7706);
        assert_eq!(notice["navi_http_port"], 7713);
        assert_eq!(notice.as_object().unwrap().len(), 16);
        assert_eq!(broadcast.next, 11.);
        // An app is connected: five a second.
        let peer = SocketAddr::from((Ipv4Addr::LOCALHOST, 9));
        bench.owner.peers.set_fallback(Fallback::Udp, peer);
        bench.send(&mut broadcast, 11.);
        receive();
        assert_eq!(broadcast.next, 11.2);
        // No network: the app is forgotten and the next notice waits 5 s.
        let failed = Sent {
            local: None,
            remote: true,
            result: Err(std::io::Error::from_raw_os_error(101)),
        };
        broadcast.collect(failed, &mut bench.owner, &bench.params, &bench.writes, 11.1);
        assert_eq!(bench.owner.peers.selected(), None);
        assert_eq!(bench.owner.ip_address, "0.0.0.0");
        assert_eq!(broadcast.next, 16.1);
    }
}
