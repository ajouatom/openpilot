// Android shares the Linux kernel ABI; the phone HUD only builds isolated
// subscribers there and never maps a queue.
#[cfg(not(all(
    target_endian = "little",
    target_pointer_width = "64",
    any(target_os = "linux", target_os = "android")
)))]
compile_error!("openpilot-msgq requires the original 64-bit little-endian Linux ABI");

mod error;
pub use error::Error;
pub const VISIONIPC_ION: bool = cfg!(feature = "visionipc-ion");
#[cfg(feature = "native-skip-miri")]
mod mapped;
#[cfg(any(feature = "native-skip-miri", test))]
mod memory;
#[cfg(feature = "native-skip-miri")]
mod notification_wait;
#[cfg(feature = "native-skip-miri")]
mod queue;
#[cfg(any(feature = "native-skip-miri", test))]
mod queue_core;
#[cfg(feature = "native-skip-miri")]
mod transport;
#[cfg(any(feature = "native-skip-miri", test))]
mod vision_types;
#[cfg(any(feature = "native-skip-miri", test))]
mod vision_wire;
#[cfg(feature = "native-skip-miri")]
pub use transport::{MultiSubscriber, Publisher, QueuedMessage, Subscriber, Subscription};
#[cfg(feature = "visionipc-ion")]
mod ion;
#[cfg(feature = "native-skip-miri")]
mod vision;
#[cfg(feature = "native-skip-miri")]
mod vision_buffer;
#[cfg(feature = "native-skip-miri")]
mod vision_memory;
#[cfg(feature = "native-skip-miri")]
mod vision_socket;
#[cfg(feature = "native-skip-miri")]
pub use vision::{RetainedBuffer, VisionClient, VisionFrame};
#[cfg(any(feature = "native-skip-miri", test))]
pub use vision_types::{VisionLayout, VisionMetadata, VisionStream};
#[cfg(feature = "native-skip-miri")]
mod vision_server;
#[cfg(feature = "native-skip-miri")]
pub use vision_buffer::VisionBufferDescriptor;
#[cfg(feature = "webcam-inactive-stream")]
pub use vision_server::UnalignedWebcamImage;
#[cfg(feature = "native-skip-miri")]
pub use vision_server::{RawVisionImage, VisionImage, VisionServer};
