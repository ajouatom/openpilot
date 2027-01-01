//! raylib and the onroad library share the DRM descriptor that comma's `magic`
//! service hands out. raylib only flips pages after it set a mode, so whoever
//! borrows the display must leave it as it was found.
use super::{failure, library, log, Result};
use openpilot_logging::record::Level;
use rustix::{
    io::IoSliceMut,
    net::{recvmsg, sockopt, RecvAncillaryBuffer, RecvAncillaryMessage, RecvFlags},
};
use std::{
    mem::MaybeUninit,
    os::{
        fd::{AsFd, AsRawFd, BorrowedFd, OwnedFd},
        unix::net::UnixStream,
    },
    time::Duration,
};

const SOCKET: &str = "/tmp/drmfd.sock";

/// Open until the process ends, like raylib's own.
pub(super) struct Drm {
    fd: OwnedFd,
    _magic: UnixStream,
}

impl Drm {
    fn receive() -> std::io::Result<Self> {
        let magic = UnixStream::connect(SOCKET)?;
        sockopt::set_socket_timeout(&magic, sockopt::Timeout::Recv, Some(Duration::from_secs(2)))?;
        let mut byte = [0; 1];
        let mut space = [MaybeUninit::uninit(); rustix::cmsg_space!(ScmRights(1))];
        let mut control = RecvAncillaryBuffer::new(&mut space);
        recvmsg(
            &magic,
            &mut [IoSliceMut::new(&mut byte)],
            &mut control,
            RecvFlags::CMSG_CLOEXEC,
        )?;
        for message in control.drain() {
            if let RecvAncillaryMessage::ScmRights(mut fds) = message {
                if let Some(fd) = fds.next() {
                    return Ok(Self { fd, _magic: magic });
                }
            }
        }
        Err(std::io::Error::other("magic sent no DRM descriptor"))
    }

    /// Take the descriptor and tell raylib, which reads `DRM_FD` when it opens
    /// its window. The guard removes the variable again.
    pub fn open() -> Result<(Self, Announced)> {
        let drm = Self::receive().map_err(|error| failure(format!("no DRM fd: {error}")))?;
        std::env::set_var("DRM_FD", drm.fd.as_raw_fd().to_string());
        Ok((drm, Announced))
    }

    pub fn fd(&self) -> BorrowedFd<'_> {
        self.fd.as_fd()
    }
}

/// Programs started later must not see a descriptor they do not have.
pub(super) struct Announced;
impl Drop for Announced {
    fn drop(&mut self) {
        std::env::remove_var("DRM_FD");
    }
}

/// After the renderer died holding the display, empty it before raylib starts.
/// `magic` keeps the DRM file open, so the planes outlive the process.
pub(super) fn reset_lost() {
    if !std::path::Path::new(SOCKET).exists() {
        return;
    }
    match Drm::receive()
        .map_err(|error| failure(error.to_string()))
        .and_then(|drm| library::turn_off_display(drm.fd()))
    {
        Ok(result) => log(
            Level::Warning,
            format!("reset the display after a crash ({result})"),
        ),
        Err(error) => log(
            Level::Warning,
            format!("could not reset the display: {error}"),
        ),
    }
}
