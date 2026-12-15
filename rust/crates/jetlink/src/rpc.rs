use crate::{contract::Identity, Deadline, Error};
use serde::{Deserialize, Serialize};
use std::{
    io::{Read, Write},
    net::Shutdown,
    os::unix::net::UnixStream,
    path::Path,
    time::Duration,
};
pub const MAX_PACKET: usize = 1 << 20;
pub const REQUEST_BYTES: usize = 29;
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Hello {
    pub ready: bool,
    #[serde(default)]
    pub jetson_peer: bool,
    pub generation: String,
    pub spec: serde_json::Value,
    pub identity: Identity,
    #[serde(default = "legacy_protocol")]
    pub protocol: u16,
    /// The daemon offers a RAM input slot (`ram_input_v1`).
    #[serde(default)]
    pub shared_input: bool,
}
/// Cleared after a slot could not be set up, so later connections in this
/// process copy frames over the socket instead of failing again.
static SHARED_INPUT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(true);
fn legacy_protocol() -> u16 {
    2
}

pub fn recv_exact(
    stream: &mut UnixStream,
    bytes: &mut [u8],
    deadline: Deadline,
) -> Result<(), Error> {
    let mut read = 0;
    while read < bytes.len() {
        stream.set_read_timeout(Some(deadline.remaining()?))?;
        match stream.read(&mut bytes[read..]) {
            Ok(0) => return Err(Error::Closed),
            Ok(n) => read += n,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(e.into()),
        }
    }
    deadline.remaining()?;
    Ok(())
}
pub fn recv_packet(stream: &mut UnixStream, deadline: Deadline) -> Result<Vec<u8>, Error> {
    let mut size = [0; 4];
    recv_exact(stream, &mut size, deadline)?;
    let size =
        usize::try_from(u32::from_le_bytes(size)).map_err(|_| Error::Contract("packet length"))?;
    if !(1..=MAX_PACKET).contains(&size) {
        return Err(Error::Contract("packet length"));
    }
    let mut bytes = vec![0; size];
    recv_exact(stream, &mut bytes, deadline)?;
    Ok(bytes)
}
pub fn send_packet(
    stream: &mut UnixStream,
    payload: &[u8],
    deadline: Deadline,
) -> Result<(), Error> {
    if !(1..=MAX_PACKET).contains(&payload.len()) {
        return Err(Error::Contract("packet length"));
    }
    let size = u32::try_from(payload.len()).map_err(|_| Error::Contract("packet length"))?;
    for mut bytes in [&size.to_le_bytes()[..], payload] {
        while !bytes.is_empty() {
            stream.set_write_timeout(Some(deadline.remaining()?))?;
            match stream.write(bytes) {
                Ok(0) => return Err(Error::Closed),
                Ok(n) => bytes = &bytes[n..],
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => return Err(e.into()),
            }
        }
    }
    deadline.remaining()?;
    Ok(())
}
pub fn generation(text: &str) -> Result<[u8; 16], Error> {
    if text.len() != 32 || !text.is_ascii() {
        return Err(Error::Contract("generation"));
    }
    let mut out = [0; 16];
    for (i, byte) in out.iter_mut().enumerate() {
        *byte = u8::from_str_radix(&text[i * 2..i * 2 + 2], 16)
            .map_err(|_| Error::Contract("generation"))?;
    }
    Ok(out)
}
pub fn encode_generation(bytes: [u8; 16]) -> String {
    bytes.iter().map(|v| format!("{v:02x}")).collect()
}

pub struct ProxyClient {
    pub jetson_peer: bool,
    source_sof: u64,
    stream: Option<UnixStream>,
    shared: Option<crate::shared_input::Writer>,
    pub generation: [u8; 16],
    pub identity: Identity,
    pub session: crate::session_contract::SessionContract,
}
impl ProxyClient {
    pub fn connect(path: &Path) -> Result<Self, Error> {
        let deadline = Deadline::after(Duration::from_millis(500))?;
        let socket = rustix::net::socket_with(
            rustix::net::AddressFamily::UNIX,
            rustix::net::SocketType::STREAM,
            rustix::net::SocketFlags::CLOEXEC | rustix::net::SocketFlags::NONBLOCK,
            None,
        )
        .map_err(std::io::Error::from)?;
        let address = rustix::net::SocketAddrUnix::new(path).map_err(std::io::Error::from)?;
        loop {
            deadline.remaining()?;
            match rustix::net::connect(&socket, &address) {
                Ok(()) => break,
                Err(rustix::io::Errno::AGAIN) => {
                    std::thread::park_timeout(Duration::from_millis(2))
                }
                Err(error) => return Err(std::io::Error::from(error).into()),
            }
        }
        let stream = UnixStream::from(socket);
        stream.set_nonblocking(false)?;
        Self::handshake(stream, deadline)
    }
    pub fn from_stream(stream: UnixStream) -> Result<Self, Error> {
        Self::handshake(stream, Deadline::after(Duration::from_millis(500))?)
    }
    fn handshake(mut stream: UnixStream, deadline: Deadline) -> Result<Self, Error> {
        send_packet(&mut stream, b"H", deadline)?;
        let reply = recv_packet(&mut stream, deadline)?;
        if reply.first() != Some(&b'J') {
            return Err(Error::Contract("owner handshake"));
        }
        let hello: Hello = serde_json::from_slice(&reply[1..])?;
        if !hello.ready {
            return Err(Error::Contract("owner readiness/model"));
        }
        let session = crate::session_contract::SessionContract::parse(
            hello.spec,
            crate::wire::Version::from_u16(hello.protocol)?,
        )?;
        let shared =
            if hello.shared_input && SHARED_INPUT.load(std::sync::atomic::Ordering::Relaxed) {
                match crate::shared_input::Writer::request(
                    &mut stream,
                    session.packed_count(),
                    deadline,
                ) {
                    Ok(writer) => Some(writer),
                    Err(error) => {
                        // The stream position is unknown now: retire this
                        // connection; the next one copies frames.
                        SHARED_INPUT.store(false, std::sync::atomic::Ordering::Relaxed);
                        eprintln!("jetlink shared input unavailable, copying frames: {error}");
                        return Err(error);
                    }
                }
            } else {
                None
            };
        Ok(Self {
            stream: Some(stream),
            jetson_peer: hello.jetson_peer,
            shared,
            source_sof: 0,
            generation: generation(&hello.generation)?,
            session,
            identity: hello.identity,
        })
    }
    pub fn set_source_sof(&mut self, source_sof: u64) {
        self.source_sof = source_sof;
    }
    pub fn dead(&self) -> bool {
        self.stream.is_none()
    }
    pub fn cancel_handle(&self) -> Result<UnixStream, Error> {
        Ok(self.stream.as_ref().ok_or(Error::Closed)?.try_clone()?)
    }
    pub fn infer(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
    ) -> Result<Vec<f32>, Error> {
        let mut trace = crate::fault::FrameTrace::new(frame);
        self.infer_traced(frame, warped, packed, deadline, reset, &mut trace)
    }
    pub(crate) fn infer_traced(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
        trace: &mut crate::fault::FrameTrace,
    ) -> Result<Vec<f32>, Error> {
        let result = self.infer_inner(frame, warped, packed, deadline, reset, trace);
        if result.is_err() {
            trace.mark_failed();
            self.close();
        }
        result
    }
    fn infer_inner(
        &mut self,
        frame: u32,
        warped: &[u8],
        packed: &[f32],
        deadline: Deadline,
        reset: bool,
        trace: &mut crate::fault::FrameTrace,
    ) -> Result<Vec<f32>, Error> {
        trace.stage("ipc_prepare");
        self.session.check_input(warped, packed)?;
        let stream = self.stream.as_mut().ok_or(Error::Closed)?;
        let request = if let Some(shared) = &mut self.shared {
            let header = encode_header(self.generation, frame, deadline, reset);
            shared.token(&header, warped, packed, self.source_sof)?
        } else {
            let mut request =
                encode_request(self.generation, frame, deadline, reset, warped, packed);
            if self.source_sof > 0 {
                request.extend(self.source_sof.to_le_bytes());
            }
            request
        };
        trace.stage("ipc_send");
        send_packet(stream, &request, deadline)?;
        trace.stage("ipc_receive");
        let reply = recv_packet(stream, deadline)?;
        trace.stage("ipc_validate");
        if reply.len() != 21 + self.session.spec.output_count()? * 4
            || reply[0] != b'R'
            || reply[1..17] != self.generation
            || reply[17..21] != frame.to_le_bytes()
        {
            return Err(Error::Contract("output identity"));
        }
        let output = decode_floats(&reply[21..])?;
        self.session.check_output(&output)?;
        deadline.remaining()?;
        Ok(output)
    }
    pub fn close(&mut self) {
        if let Some(stream) = self.stream.take() {
            if let Err(error) = stream.shutdown(Shutdown::Both) {
                if error.kind() != std::io::ErrorKind::NotConnected {
                    eprintln!("jetlink socket close: {error}");
                }
            }
        }
    }
}
impl Drop for ProxyClient {
    fn drop(&mut self) {
        self.close();
    }
}
/// The 29 bytes after the request kind: generation, frame, deadline, reset.
pub fn encode_header(generation: [u8; 16], frame: u32, deadline: Deadline, reset: bool) -> Vec<u8> {
    let mut header = Vec::with_capacity(REQUEST_BYTES);
    header.extend(generation);
    header.extend(frame.to_le_bytes());
    header.extend(deadline.0.to_le_bytes());
    header.push(u8::from(reset));
    header
}
pub fn encode_request(
    generation: [u8; 16],
    frame: u32,
    deadline: Deadline,
    reset: bool,
    warped: &[u8],
    packed: &[f32],
) -> Vec<u8> {
    // infer_inner may append the 8-byte camera timestamp on the socket path.
    let size = 1 + REQUEST_BYTES + warped.len() + std::mem::size_of_val(packed);
    let mut request = Vec::with_capacity(size + 8);
    request.push(b'I');
    request.extend(generation);
    request.extend(frame.to_le_bytes());
    request.extend(deadline.0.to_le_bytes());
    request.push(u8::from(reset));
    request.extend_from_slice(warped);
    for value in packed {
        request.extend(value.to_le_bytes());
    }
    request
}
pub fn decode_floats(bytes: &[u8]) -> Result<Vec<f32>, Error> {
    Ok(float_values(bytes)?.collect())
}

pub(crate) fn float_values(bytes: &[u8]) -> Result<impl Iterator<Item = f32> + '_, Error> {
    if !bytes.len().is_multiple_of(4) {
        return Err(Error::Contract("float32 bytes"));
    }
    Ok(bytes
        .chunks_exact(4)
        .map(|v| f32::from_le_bytes([v[0], v[1], v[2], v[3]])))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn optional_camera_timestamp_fits_without_growing_the_request() {
        let packed = [-1.25, 0.5];
        let image = [1, 2, 3, 4];
        let mut bytes = encode_request([7; 16], 42, Deadline(100), true, &image, &packed);
        let start = 1 + REQUEST_BYTES;
        let end = start + image.len();
        assert_eq!(&bytes[start..end], &image);
        assert_eq!(decode_floats(&bytes[end..]).unwrap(), packed);
        assert!(decode_floats(&bytes[end + 1..]).is_err());
        let capacity = bytes.capacity();
        let len = bytes.len();
        bytes.extend(123_u64.to_le_bytes());
        assert_eq!(bytes.capacity(), capacity);
        assert_eq!(&bytes[len..], &123_u64.to_le_bytes());
    }
}
