use serde::Serialize;
use std::{
    collections::BTreeMap,
    net::SocketAddr,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Fallback {
    Udp,
    Http,
}

#[derive(Default, Debug, Serialize)]
pub struct PeerState {
    revision: u64,
    #[serde(skip)]
    http_seen: Option<Instant>,
    tcp: BTreeMap<u64, (SocketAddr, u64)>,
    #[serde(skip)]
    fallback: BTreeMap<Fallback, (SocketAddr, u64)>,
}

impl PeerState {
    pub fn selected(&self) -> Option<SocketAddr> {
        self.selected_at(Instant::now())
    }
    fn selected_at(&self, now: Instant) -> Option<SocketAddr> {
        if let Some((addr, _)) = self.tcp.values().max_by_key(|v| v.1) {
            return Some(*addr);
        }
        // HTTP has no disconnect event. Match the UDP silence window,
        // without aging out a live UDP sender or changing TCP ownership.
        let http_live = self
            .http_seen
            .is_some_and(|seen| now.duration_since(seen) < Duration::from_secs(10));
        self.fallback
            .iter()
            .filter_map(|(kind, value)| (*kind != Fallback::Http || http_live).then_some(value))
            .max_by_key(|v| v.1)
            .map(|v| v.0)
    }
    pub fn set_tcp(&mut self, token: u64, peer: SocketAddr) -> Option<SocketAddr> {
        self.revision += 1;
        self.tcp.insert(token, (peer, self.revision));
        self.selected()
    }
    pub fn clear_tcp(&mut self, token: u64) -> Option<SocketAddr> {
        self.tcp.remove(&token);
        self.selected()
    }
    pub fn set_fallback(&mut self, transport: Fallback, peer: SocketAddr) -> Option<SocketAddr> {
        self.revision += 1;
        if transport == Fallback::Http {
            self.http_seen = Some(Instant::now());
        }
        self.fallback.insert(transport, (peer, self.revision));
        self.selected()
    }
    pub fn clear_fallback(&mut self, transport: Fallback) -> Option<SocketAddr> {
        self.fallback.remove(&transport);
        self.selected()
    }
    pub fn clear(&mut self) {
        self.tcp.clear();
        self.fallback.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn silent_http_peer_expires_even_behind_tcp() {
        let mut peers = PeerState::default();
        let http = SocketAddr::from(([127, 0, 0, 1], 7705));
        let udp = SocketAddr::from(([127, 0, 0, 2], 7705));
        let tcp = SocketAddr::from(([127, 0, 0, 3], 7712));
        peers.set_fallback(Fallback::Http, http);
        let deadline = peers.http_seen.unwrap() + Duration::from_secs(10);
        assert_eq!(
            peers.selected_at(deadline - Duration::from_millis(1)),
            Some(http)
        );
        assert_eq!(peers.selected_at(deadline), None);

        peers.set_fallback(Fallback::Udp, udp);
        peers.set_fallback(Fallback::Http, http);
        assert_eq!(peers.selected(), Some(http));
        let deadline = peers.http_seen.unwrap() + Duration::from_secs(10);
        peers.set_tcp(1, tcp);
        assert_eq!(peers.selected_at(deadline), Some(tcp));
        peers.clear_tcp(1);
        assert_eq!(peers.selected_at(deadline), Some(udp));
        peers.clear_fallback(Fallback::Udp);
        assert_eq!(peers.selected_at(deadline), None);
    }
}
