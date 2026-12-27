use super::{
    Params, ReadError, WriteError,
    storage::{lock, replace},
};

const RECOVERY: &str = "CwebPushRecoveryBoot";

impl Params {
    /// Whether the phone hears about the recovery page when the device starts.
    pub fn recovery_push(&self) -> Result<bool, ReadError> {
        match self.setting_int(RECOVERY) {
            Err(ReadError::MissingKey) => Ok(false),
            value => Ok(value? == 1),
        }
    }

    pub fn set_recovery_push(&self, enabled: bool) -> Result<(), WriteError> {
        let Self(namespace, root, ..) = self;
        let _lock = lock(root)?;
        replace(root, namespace, RECOVERY, if enabled { "1" } else { "0" })?;
        Ok(())
    }
}
