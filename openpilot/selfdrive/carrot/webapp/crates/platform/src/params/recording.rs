use super::{
    Params, ReadError, WriteError,
    storage::{lock, replace},
};

impl Params {
    /// Set an absolute request. The UI owns the recorder and may reset this
    /// flag; only its uiDebug stream can confirm the recording state.
    pub fn request_recording(&self, enabled: bool) -> Result<(), WriteError> {
        const KEY: &str = "ScreenRecord";
        let Self(namespace, root, ..) = self;
        let _lock = lock(root)?;
        let value = if enabled { "1" } else { "0" };
        match self.value(KEY, 1) {
            Ok(bytes) if bytes == value.as_bytes() => return Ok(()),
            Ok(_) | Err(ReadError::MissingKey) => (),
            Err(error) => return Err(error.into()),
        }
        replace(root, namespace, KEY, value)?;
        if self.value(KEY, 1)? != value.as_bytes() {
            return Err(WriteError::Conflict);
        }
        Ok(())
    }
}
