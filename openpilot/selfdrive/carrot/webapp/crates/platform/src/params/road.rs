use super::{
    Params, WriteError,
    storage::{lock, replace},
};

const ACTIVE: &str = "CarrotVisionActive";

impl Params {
    /// The owner's Carrot Vision switch. Absent is off, as in manager.
    pub fn road_enabled(&self) -> bool {
        self.setting_int("CarrotVisionEnabled") == Ok(1)
    }

    /// The road encoder checks this before every picture. Manager clears it at
    /// startup and when the ignition goes off, so compare with the stored value.
    pub fn set_road_active(&self, active: bool) -> Result<(), WriteError> {
        if (self.setting_int(ACTIVE) == Ok(1)) == active {
            return Ok(());
        }
        let Self(namespace, root, ..) = self;
        let _lock = lock(root)?;
        replace(root, namespace, ACTIVE, if active { "1" } else { "0" })?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{env, fs};

    #[test]
    fn the_encoder_switch_is_written_only_when_it_changes() {
        let root = env::temp_dir().join(format!("carrot-road-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir_all(root.join("d")).unwrap();
        fs::write(root.join(".lock"), "").unwrap();
        let params = Params::open(&root, "d").unwrap();
        let file = root.join("d").join(ACTIVE);
        assert!(!params.road_enabled());
        params.set_road_active(false).unwrap();
        assert!(!file.exists());
        params.set_road_active(true).unwrap();
        assert_eq!(fs::read(&file).unwrap(), b"1");
        // Manager removes it at the end of a drive.
        fs::remove_file(&file).unwrap();
        params.set_road_active(true).unwrap();
        assert_eq!(fs::read(&file).unwrap(), b"1");
        params.set_road_active(false).unwrap();
        assert_eq!(fs::read(&file).unwrap(), b"0");
        fs::write(root.join("d/CarrotVisionEnabled"), "1").unwrap();
        assert!(params.road_enabled());
        fs::remove_dir_all(root).unwrap();
    }
}
