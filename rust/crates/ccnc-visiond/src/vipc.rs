//! Latest-frame reads from the runtime's native VisionIPC client.

use crate::nv12::Layout;
use openpilot_msgq::{VisionClient, VisionMetadata, VisionStream};
use std::time::{Duration, Instant};

const RETRY: Duration = Duration::from_millis(100);
const NO_FRAME: Duration = Duration::from_secs(1);

pub struct Frame {
    pub frame_id: u32,
    pub timestamp_sof: u64,
    pub layout: Layout,
    pub nv12: Vec<u8>,
}

pub struct Client {
    stream: VisionStream,
    server: &'static str,
    client: Option<VisionClient>,
    retry_at: Instant,
    last_packet: Instant,
    discard_through_sof: u64,
}

impl Client {
    pub fn new(stream: VisionStream, server: &'static str) -> Self {
        let now = Instant::now();
        Self {
            stream,
            server,
            client: None,
            retry_at: now,
            last_packet: now,
            discard_through_sof: 0,
        }
    }

    pub fn connected(&self) -> bool {
        self.client.as_ref().is_some_and(VisionClient::is_connected)
    }

    fn poll_metadata(&mut self) -> Result<Option<VisionMetadata>, String> {
        if !self.connected() {
            if Instant::now() < self.retry_at {
                return Ok(None);
            }
            self.retry_at = Instant::now() + RETRY;
            let client = match &mut self.client {
                Some(client) => client,
                None => self
                    .client
                    .insert(VisionClient::new(self.server, self.stream, true).map_err(|e| e.to_string())?),
            };
            if !client.connect().map_err(|e| e.to_string())? {
                return Ok(None);
            }
            self.last_packet = Instant::now();
        }
        let client = self.client.as_mut().ok_or_else(|| "no vision client".to_owned())?;
        if let Some(frame) = client.receive(Duration::ZERO).map_err(|e| e.to_string())? {
            self.last_packet = Instant::now();
            return Ok(Some(*frame.metadata()));
        }
        if self.last_packet.elapsed() >= NO_FRAME {
            self.client = None;
        }
        Ok(None)
    }

    pub fn poll(&mut self) -> Option<Frame> {
        match self.poll_frame() {
            Ok(frame) => frame,
            Err(err) => {
                if self.connected() {
                    eprintln!("ccnc_visiond: {:?} camera reconnecting: {err}", self.stream);
                }
                self.client = None;
                self.retry_at = Instant::now() + RETRY;
                None
            }
        }
    }

    fn poll_frame(&mut self) -> Result<Option<Frame>, String> {
        let Some(metadata) = self.poll_metadata()? else {
            return Ok(None);
        };
        let now = crate::boottime_ns();
        if metadata.timestamp_sof <= self.discard_through_sof
            || !now
                .checked_sub(metadata.timestamp_sof)
                .is_some_and(|age| age <= NO_FRAME.as_nanos() as u64)
        {
            return Ok(None);
        }
        let buffer = self
            .client
            .as_ref()
            .ok_or_else(|| "no vision client".to_owned())?
            .retained_buffer(metadata.index)
            .map_err(|e| e.to_string())?;
        let layout = buffer.layout();
        let frame_id = u64::from(metadata.frame_id);
        if buffer.frame_id().map_err(|e| e.to_string())? != frame_id {
            return Ok(None);
        }
        let mut nv12 = vec![0; layout.len];
        buffer.copy_into(&mut nv12).map_err(|e| e.to_string())?;
        if buffer.frame_id().map_err(|e| e.to_string())? != frame_id {
            return Ok(None);
        }
        self.discard_through_sof = metadata.timestamp_sof;
        Ok(Some(Frame {
            frame_id: metadata.frame_id,
            timestamp_sof: metadata.timestamp_sof,
            layout: Layout {
                width: layout.width,
                height: layout.height,
                stride: layout.stride,
                uv_offset: layout.uv_offset,
            },
            nv12,
        }))
    }
}
