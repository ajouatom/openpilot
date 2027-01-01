use crate::health::{CanHealth, Health};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
pub struct Control {
    pub request: u8,
    pub value: u16,
    pub index: u16,
    #[serde(default)]
    pub timeout_ms: u32,
}

impl Control {
    pub const fn new(request: u8, value: u16, index: u16) -> Self {
        Self {
            request,
            value,
            index,
            timeout_ms: 0,
        }
    }
}

pub trait Transport {
    type Error;
    fn control_read(&self, command: Control, output: &mut [u8]) -> Result<i32, Self::Error>;
    fn control_write(&self, command: Control) -> Result<i32, Self::Error>;
}

#[derive(Debug, thiserror::Error)]
pub enum Error<E> {
    #[error("Panda transport failed: {0}")]
    Transport(E),
    #[error("Panda returned {returned} bytes for a {capacity}-byte buffer")]
    ReadLength { returned: i32, capacity: usize },
    #[error("Panda firmware out of date. Run pandad.py to update.")]
    FirmwareOutdated,
}

pub struct Device<T> {
    transport: T,
    hardware_type: u8,
    bus_offset: u32,
}

impl<T: Transport> Device<T> {
    pub fn connect(transport: T, bus_offset: u32) -> Result<Self, Error<T::Error>> {
        let mut device = Self {
            transport,
            hardware_type: 0,
            bus_offset,
        };
        let (_, hardware) = device.read::<1>(Control::new(0xc1, 0, 0))?;
        device.hardware_type = hardware[0];
        device.control(Control::new(0xc0, 0, 0))?;
        Ok(device)
    }

    pub fn transport(&self) -> &T {
        &self.transport
    }
    pub const fn hardware_type(&self) -> u8 {
        self.hardware_type
    }
    pub const fn bus_offset(&self) -> u32 {
        self.bus_offset
    }

    pub fn control(&self, command: Control) -> Result<(), Error<T::Error>> {
        self.transport
            .control_write(command)
            .map_err(Error::Transport)?;
        Ok(())
    }

    fn read<const N: usize>(&self, command: Control) -> Result<(i32, [u8; N]), Error<T::Error>> {
        let mut bytes = [0; N];
        let count = self
            .transport
            .control_read(command, &mut bytes)
            .map_err(Error::Transport)?;
        if count > 0 && usize::try_from(count).map_or(true, |count| count > N) {
            return Err(Error::ReadLength {
                returned: count,
                capacity: N,
            });
        }
        Ok((count, bytes))
    }

    /// None also for a short reply: read on, its zeros are an ignition that is off.
    pub fn health(&self) -> Result<Option<Health>, Error<T::Error>> {
        let (count, bytes) = self.read(Control::new(0xd2, 0, 0))?;
        Ok((count == bytes.len() as i32).then(|| Health::from_packet(&bytes)))
    }

    pub fn can_health(&self, bus: u16) -> Result<Option<CanHealth>, Error<T::Error>> {
        let (count, bytes) = self.read(Control::new(0xc2, bus, 0))?;
        Ok((count == bytes.len() as i32).then(|| CanHealth::from_packet(&bytes)))
    }

    pub fn fan_speed(&self) -> Result<u16, Error<T::Error>> {
        let (_, bytes) = self.read(Control::new(0xb2, 0, 0))?;
        Ok(u16::from_le_bytes(bytes))
    }

    pub fn serial(&self) -> Result<Option<Vec<u8>>, Error<T::Error>> {
        let (count, bytes) = self.read::<16>(Control::new(0xd0, 0, 0))?;
        Ok((count >= 0).then(|| {
            let end = bytes
                .iter()
                .position(|byte| *byte == 0)
                .unwrap_or(bytes.len());
            bytes[..end].to_vec()
        }))
    }

    pub fn serial_read(&self, port: u16) -> Result<Vec<u8>, Error<T::Error>> {
        let mut result = Vec::new();
        // panda.cc: at most one debug ring (0x400 bytes) per call. Unbounded, a panda printing
        // faster than this drains kept the loop and the heartbeat behind it stuck for seconds
        // -> panda SILENT (TUCSON 4TH GEN, 2026-11-11).
        for _ in 0..0x400 / 64 {
            let (count, bytes) = self.read::<64>(Control::new(0xe0, port, 0))?;
            if count <= 0 {
                break;
            }
            let length = usize::try_from(count).map_err(|_| Error::ReadLength {
                returned: count,
                capacity: 64,
            })?;
            result.extend_from_slice(&bytes[..length]);
        }
        Ok(result)
    }

    pub fn firmware_signature(&self) -> Result<Option<[u8; 128]>, Error<T::Error>> {
        let (first_count, first) = self.read::<64>(Control::new(0xd3, 0, 0))?;
        let (second_count, second) = self.read::<64>(Control::new(0xd4, 0, 0))?;
        if first_count != 64 || second_count != 64 {
            return Ok(None);
        }
        let mut signature = [0; 128];
        signature[..64].copy_from_slice(&first);
        signature[64..].copy_from_slice(&second);
        Ok(Some(signature))
    }

    pub fn configure(
        &self,
        loopback: bool,
        skip_firmware_check: bool,
        mut read_file: impl FnMut(&str) -> Vec<u8>,
    ) -> Result<(), Error<T::Error>> {
        if loopback {
            self.control(Control::new(0xe5, 1, 0))?;
        }
        for bus in 0..3 {
            self.control(Control::new(0xe8, bus, 1))?;
        }
        let mut matches = false;
        if let Some(signature) = self.firmware_signature()? {
            'paths: for directory in ["../../../panda/board/obj/", "../../panda/board/obj/"] {
                for filename in ["panda.bin.signed", "panda_h7.bin.signed"] {
                    let content = read_file(&format!("{directory}{filename}"));
                    if content.ends_with(&signature) {
                        matches = true;
                        break 'paths;
                    }
                }
            }
        }
        if !matches && !skip_firmware_check {
            return Err(Error::FirmwareOutdated);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;

    /// A debug ring holding `left` bytes, handed out at most `chunk` bytes per control read.
    struct Ring {
        chunk: i32,
        left: Cell<i32>,
        reads: Cell<u32>,
    }
    impl Transport for Ring {
        type Error = ();
        fn control_read(&self, command: Control, output: &mut [u8]) -> Result<i32, ()> {
            assert_eq!((command.request, command.value), (0xe0, 0));
            self.reads.set(self.reads.get() + 1);
            let count = self.chunk.min(self.left.get()).min(output.len() as i32);
            self.left.set(self.left.get() - count);
            Ok(count)
        }
        fn control_write(&self, _: Control) -> Result<i32, ()> {
            unreachable!("serial_read only reads")
        }
    }
    /// Answers every read with the first `0` bytes of a packet full of ones.
    struct Short(i32);
    impl Transport for Short {
        type Error = ();
        fn control_read(&self, _: Control, output: &mut [u8]) -> Result<i32, ()> {
            if let Ok(count) = usize::try_from(self.0) {
                output[..count].fill(1);
            }
            Ok(self.0)
        }
        fn control_write(&self, _: Control) -> Result<i32, ()> {
            unreachable!("health only reads")
        }
    }

    #[test]
    fn a_short_health_reply_is_no_ignition_that_is_off() {
        let panda = |count| Device {
            transport: Short(count),
            hardware_type: 0,
            bus_offset: 0,
        };
        for count in -1..=64 {
            if let Some(health) = panda(count.min(59)).health().unwrap() {
                assert_eq!((count.min(59), health.ignition_line), (59, 1));
            }
            assert_eq!(panda(count).can_health(0).unwrap().is_some(), count == 64);
        }
        assert!(panda(59).health().unwrap().is_some());
    }

    fn panda(chunk: i32, left: i32) -> Device<Ring> {
        Device {
            transport: Ring {
                chunk,
                left: Cell::new(left),
                reads: Cell::new(0),
            },
            hardware_type: 0,
            bus_offset: 0,
        }
    }

    #[test]
    fn a_flooding_panda_is_drained_one_debug_ring_per_call() {
        // Four rings' worth: without the bound the first call returns all of it and fails at once.
        let panda = panda(64, 0x1000);
        assert_eq!(panda.serial_read(0).unwrap().len(), 0x400);
        assert_eq!(panda.transport.reads.get(), 16);
        assert_eq!(panda.serial_read(0).unwrap().len(), 0x400);
        assert_eq!(panda.transport.reads.get(), 32);
    }

    #[test]
    fn a_short_ring_ends_at_the_first_empty_read() {
        let panda = panda(64, 100);
        assert_eq!(panda.serial_read(0).unwrap().len(), 100);
        assert_eq!(panda.transport.reads.get(), 3);
        assert!(panda.serial_read(0).unwrap().is_empty());
        assert_eq!(panda.transport.reads.get(), 4);
    }
}
