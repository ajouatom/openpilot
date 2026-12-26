use super::{
    Params, ReadError, WriteError,
    storage::{lock, replace},
};

impl Params {
    /// ClusterHud defaults to 0 when absent. Only mode 1 owns the stream.
    pub fn navi_stream_allowed(&self) -> bool {
        match self.setting_int("ClusterHud") {
            Ok(mode) => mode != 1,
            Err(ReadError::MissingKey) => true,
            Err(_) => false,
        }
    }

    /// The media producer detects a new request by comparing opaque strings.
    pub fn request_navi_bootstrap(&self) -> Result<(), WriteError> {
        let Self(namespace, root, ..) = self;
        let nonce = getrandom::u64().map_err(|_| WriteError::Unavailable)?;
        let _lock = lock(root)?;
        replace(
            root,
            namespace,
            "CarrotNaviWebBootstrapRequest",
            &format!("{nonce:016x}"),
        )?;
        Ok(())
    }

    pub fn set_navi_hud_profile(&self, active: bool) -> Result<(), WriteError> {
        let Self(namespace, root, ..) = self;
        let _lock = lock(root)?;
        let value = if active { "1" } else { "0" };
        replace(root, namespace, "CarrotNaviHudMapProfile", value)?;
        Ok(())
    }
}
