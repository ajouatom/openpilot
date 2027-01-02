//! JLNK extension. Only the negotiated link owner reads the local datagram queue.
//! The driving reply is delivered before after_reply gets a chance to send.
use std::{
    io,
    os::unix::{fs::PermissionsExt, net::UnixDatagram},
};
pub const KEY: &str = "carrot_worldview_v2";
pub const SCHEMA: &str = "c675cc7aeda75801935a3d5f09303e565c9b932e25c822fd503b6a4824e51a27";
pub const MODEL: u64 = 0xe726f2f8c9c7831b;
pub const REQ: usize = 16290;
pub const RESP: usize = 2787;
pub const TTL: u64 = 150_000_000;
pub const PHONE: &str = "/dev/shm/jetlink-worldview-v2.sock";
pub const DAEMON: &str = "/dev/shm/worldviewd-v2.sock";
pub fn offered(h: &serde_json::Value) -> bool {
    [h, &h["features"], &h["capabilities"]]
        .iter()
        .any(|a| a[KEY] == SCHEMA)
}
pub fn bind(path: &str) -> io::Result<UnixDatagram> {
    match std::fs::remove_file(path) {
        Ok(()) => {}
        Err(e) if e.kind() == io::ErrorKind::NotFound => {}
        Err(e) => return Err(e),
    }
    let socket = UnixDatagram::bind(path)?;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600))?;
    socket.set_nonblocking(true)?;
    Ok(socket)
}
pub fn checksum(p: &[u8]) -> u32 {
    let mut crc = crc32fast::Hasher::new();
    crc.update(&p[..52]);
    crc.update(&p[56..]);
    crc.finalize()
}
fn word(x: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(x[i..i + 4].try_into().unwrap())
}
fn long(x: &[u8], i: usize) -> u64 {
    u64::from_le_bytes(x[i..i + 8].try_into().unwrap())
}
fn finite(v: &[u8]) -> bool {
    v.chunks_exact(2).all(|h| h[1] & 0x7c != 0x7c)
}
pub fn valid(p: &[u8], session: u32, now: u64) -> bool {
    p.len() == REQ
        && p[..6] == *b"WVW2\x02\0"
        && p[6] < 8
        && p[7] == 0
        && word(p, 12) == session
        && long(p, 16) <= long(p, 24)
        && long(p, 24) <= now
        && now - long(p, 16) <= TTL
        && p[40] <= 2
        && p[46] < 8
        && p[47] == 0
        && word(p, 48) == 16234
        && word(p, 52) == checksum(p)
        && finite(&p[56..16128])
        && p[16128..].iter().all(|m| *m < 2)
}
pub fn response(p: &[u8], frame: u32, session: u32) -> bool {
    p.len() == RESP
        && word(p, 0) == frame
        && word(p, 4) == session
        && long(p, 8) == MODEL
        && p[16] <= 4
        && p[17] == 0
        && p[22] <= 3
        && crc32fast::hash(&p[..2783]) == word(p, 2783)
        && if p[16] == 0 {
            finite(&p[23..2783])
        } else {
            p[23..2783].iter().all(|x| *x == 0)
        }
}
pub fn decode(p: &[u8], frame: u32, session: u32) -> Option<Vec<f32>> {
    if !response(p, frame, session) || p[16] != 0 {
        return None;
    }
    Some(
        p[23..2783]
            .chunks_exact(2)
            .map(|q| openpilot_parallax::math::from_half(u16::from_le_bytes([q[0], q[1]])))
            .collect(),
    )
}
pub struct Link {
    socket: UnixDatagram,
    peer: std::path::PathBuf,
    session: u32,
    flight: Option<(u32, u64)>,
    last: u32,
    queued: Option<Vec<u8>>,
}
impl Link {
    pub fn open() -> io::Result<Self> {
        Ok(Self {
            socket: bind(PHONE)?,
            peer: DAEMON.into(),
            session: (crate::now_ns() as u32).max(1),
            flight: None,
            last: 0,
            queued: None,
        })
    }
    pub fn next_request(&mut self) -> Option<Vec<u8>> {
        let now = crate::now_ns();
        let mut buf = [0; REQ + 1];
        for _ in 0..12 {
            let Ok((n, peer)) = self.socket.recv_from(&mut buf) else {
                break;
            };
            if peer.as_pathname() != Some(self.peer.as_path()) {
                continue;
            }
            if n == 1 {
                let _ = self.socket.send_to(&self.session.to_le_bytes(), &self.peer);
            } else if valid(&buf[..n], self.session, now) && word(&buf, 8) > self.last {
                self.last = word(&buf, 8);
                self.queued = Some(buf[..n].to_vec());
            }
        }
        if self
            .flight
            .is_some_and(|(_, time)| now.saturating_sub(time) <= TTL)
        {
            return None;
        }
        self.flight = None;
        let p = self.queued.take()?;
        let ts = long(&p, 16);
        if now.saturating_sub(ts) > TTL {
            return None;
        }
        self.flight = Some((word(&p, 8), ts));
        Some(p)
    }
    pub fn deliver(&mut self, p: &[u8]) {
        if let Some((id, when)) = self.flight {
            if response(p, id, self.session) {
                self.flight = None;
                if crate::now_ns().saturating_sub(when) <= TTL {
                    let _ = self.socket.send_to(p, &self.peer);
                }
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn latest_datagram_waits_until_response() {
        let dir = tempfile::tempdir().unwrap();
        let a = dir.path().join("phone");
        let b = dir.path().join("daemon");
        let mut link = Link {
            socket: bind(a.to_str().unwrap()).unwrap(),
            peer: b.clone(),
            session: 8,
            flight: None,
            last: 0,
            queued: None,
        };
        let daemon = bind(b.to_str().unwrap()).unwrap();
        let send = |i: u32| {
            let mut p = vec![0; REQ];
            p[..6].copy_from_slice(b"WVW2\x02\0");
            p[8..12].copy_from_slice(&i.to_le_bytes());
            p[12] = 8;
            let now = crate::now_ns();
            p[16..24].copy_from_slice(&now.to_le_bytes());
            p[24..32].copy_from_slice(&now.to_le_bytes());
            p[48..52].copy_from_slice(&16234u32.to_le_bytes());
            let c = checksum(&p);
            p[52..56].copy_from_slice(&c.to_le_bytes());
            daemon.send_to(&p, &a).unwrap();
        };
        send(1);
        assert_eq!(word(&link.next_request().unwrap(), 8), 1);
        send(2);
        send(3);
        assert!(link.next_request().is_none());
        let mut reply = vec![0; RESP];
        reply[0] = 1;
        reply[4] = 8;
        reply[8..16].copy_from_slice(&MODEL.to_le_bytes());
        let crc = crc32fast::hash(&reply[..2783]);
        reply[2783..].copy_from_slice(&crc.to_le_bytes());
        link.deliver(&reply);
        let mut buf = [0; RESP];
        assert_eq!(daemon.recv(&mut buf).unwrap(), RESP);
        assert_eq!(buf.as_slice(), reply);
        assert_eq!(word(&link.next_request().unwrap(), 8), 3);
    }
    #[test]
    fn strict_hello() {
        assert!(!offered(&serde_json::json!({KEY:true})));
        assert!(offered(&serde_json::json!({"features":{KEY:SCHEMA}})));
    }
    #[test]
    fn reject_invalid() {
        let mut p = vec![0; RESP];
        p[8..16].copy_from_slice(&MODEL.to_le_bytes());
        let seal = |p: &mut [u8]| {
            let c = crc32fast::hash(&p[..2783]);
            p[2783..].copy_from_slice(&c.to_le_bytes());
        };
        seal(&mut p);
        // Jetlink .101 pack_wv_resp, zero logits and identity.
        assert_eq!(word(&p, 2783), 0x62c396e4);
        assert_eq!(decode(&p, 0, 0).unwrap().len(), 1380);
        assert!(!response(&p, 1, 0));
        assert!(!response(&p, 0, 1));
        p[23] = 1;
        assert!(!response(&p, 0, 0));
        p[24] = 0x7c;
        seal(&mut p);
        assert!(!response(&p, 0, 0));
        p[24] = 0;
        p[16] = 1;
        seal(&mut p);
        assert!(!response(&p, 0, 0));
    }
}
