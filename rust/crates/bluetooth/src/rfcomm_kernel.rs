//! RFCOMM client socket for classic (PIN) ELM327 dongles (joongyu01 obd/elm327.py `BleLink._classic`). Neither std
//! nor rustix builds a `sockaddr_rc`, so this is the one libc boundary obdd needs for them.
use std::{
    io,
    os::fd::{AsRawFd, FromRawFd, OwnedFd},
    time::Duration,
};

/// linux/include/net/bluetooth/bluetooth.h
const BTPROTO_RFCOMM: libc::c_int = 3;

/// linux/include/net/bluetooth/rfcomm.h `struct sockaddr_rc`; `bdaddr_t` is packed and in reverse byte order.
#[repr(C)]
struct SockaddrRc {
    family: libc::sa_family_t,
    bdaddr: [u8; 6],
    channel: u8,
}

/// `bdaddr_t` of "AA:BB:CC:DD:EE:FF": the bytes in reverse order (BlueZ `str2ba`).
fn bdaddr(address: &str) -> Option<[u8; 6]> {
    let mut parts = address.split(':');
    let mut out = [0_u8; 6];
    for slot in out.iter_mut().rev() {
        let part = parts.next().filter(|part| part.len() == 2)?;
        *slot = u8::from_str_radix(part, 16).ok()?;
    }
    parts.next().is_none().then_some(out)
}

/// A connected RFCOMM stream to `address` on `channel`. The connect waits at most `timeout` (SO_SNDTIMEO, which
/// rfcomm_sock_connect honours), like the original's `settimeout(15)`; reads and writes then block.
pub fn connect(address: &str, channel: u8, timeout: Duration) -> io::Result<OwnedFd> {
    let bdaddr = bdaddr(address)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "invalid Bluetooth address"))?;
    let kind = libc::SOCK_STREAM | libc::SOCK_CLOEXEC;
    // SAFETY: socket(2) takes no pointers; a non-negative result is a new descriptor.
    let raw = unsafe { libc::socket(libc::AF_BLUETOOTH, kind, BTPROTO_RFCOMM) };
    if raw < 0 {
        return Err(io::Error::last_os_error());
    }
    // SAFETY: raw is a fresh descriptor that nothing else owns.
    let socket = unsafe { OwnedFd::from_raw_fd(raw) };
    let wait = libc::timeval {
        tv_sec: libc::time_t::try_from(timeout.as_secs()).unwrap_or(libc::time_t::MAX),
        tv_usec: libc::suseconds_t::try_from(timeout.subsec_micros()).unwrap_or(0),
    };
    let size = size_of::<libc::timeval>() as libc::socklen_t;
    // SAFETY: setsockopt reads one timeval of `size` bytes during this call; wait and the fd stay live.
    let set = unsafe {
        libc::setsockopt(
            socket.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_SNDTIMEO,
            (&raw const wait).cast(),
            size,
        )
    };
    if set < 0 {
        return Err(io::Error::last_os_error());
    }
    let peer = SockaddrRc {
        family: libc::AF_BLUETOOTH as libc::sa_family_t,
        bdaddr,
        channel,
    };
    let size = size_of::<SockaddrRc>() as libc::socklen_t;
    // SAFETY: connect reads one sockaddr_rc of `size` bytes during this call; peer and the fd stay live.
    if unsafe { libc::connect(socket.as_raw_fd(), (&raw const peer).cast(), size) } < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(socket)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sockaddr_rc_has_the_kernel_layout() {
        // 9 bytes and padding; the kernel takes anything up to the end of rc_channel
        assert_eq!(size_of::<SockaddrRc>(), 10);
        assert_eq!(std::mem::offset_of!(SockaddrRc, bdaddr), 2);
        assert_eq!(std::mem::offset_of!(SockaddrRc, channel), 8);
    }

    #[test]
    fn addresses_go_in_reverse_byte_order() {
        let ours = [0x0D, 0xC7, 0x42, 0x17, 0x99, 0x11];
        assert_eq!(bdaddr("11:99:17:42:C7:0D"), Some(ours));
        assert_eq!(bdaddr("11:99:17:42:c7:0d"), Some(ours));
        for bad in [
            "11:99:17:42:C7",
            "11:99:17:42:C7:0D:00",
            "11:99:17:42:C7:GG",
            "1:99:17:42:C7:0D0",
            "",
        ] {
            assert_eq!(bdaddr(bad), None, "{bad}");
        }
    }

    #[test]
    fn a_bad_address_never_opens_a_socket() {
        let refused = connect("OBDII", 1, Duration::from_secs(1)).unwrap_err();
        assert_eq!(refused.kind(), io::ErrorKind::InvalidInput);
    }
}
