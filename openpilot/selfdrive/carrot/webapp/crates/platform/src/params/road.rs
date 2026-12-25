use super::{Params, WriteError, storage::publish};
use rustix::{
    fs::{AtFlags, unlinkat},
    io::Errno,
};

const DRIVER_VIEW: &str = "IsDriverViewEnabled";

impl Params {
    /// The owner's Carrot Vision switch. Absent is off, as in manager.
    pub fn road_enabled(&self) -> bool {
        self.setting_int("CarrotVisionEnabled") == Ok(1)
    }

    /// Manager runs the cameras while this is set, and the car cannot start driving
    /// until it is cleared again. The device's own preview uses the same key.
    pub fn set_driver_view(&self, active: bool) -> Result<(), WriteError> {
        if (self.setting_int(DRIVER_VIEW) == Ok(1)) == active {
            return Ok(());
        }
        // Manager clears it when it starts, so it need not last. The car waits for the
        // release, which must neither wait for the disk nor for another writer's lock.
        let Self(namespace, root, ..) = self;
        if active {
            return Ok(publish(root, namespace, DRIVER_VIEW, "1", false)?);
        }
        match unlinkat(&namespace.0, DRIVER_VIEW, AtFlags::empty()) {
            Ok(()) | Err(Errno::NOENT) => Ok(()),
            Err(_) => Err(WriteError::Unavailable),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{env, fs};

    #[test]
    fn the_driver_view_is_written_only_when_it_changes() {
        let root = env::temp_dir().join(format!("carrot-road-{:016x}", getrandom::u64().unwrap()));
        fs::create_dir_all(root.join("d")).unwrap();
        // Another writer that holds the lock is not waited for.
        let lock = fs::File::create(root.join(".lock")).unwrap();
        crate::lock_exclusive(&lock, std::time::Duration::ZERO).unwrap();
        let params = Params::open(&root, "d").unwrap();
        let file = root.join("d").join(DRIVER_VIEW);
        params.set_driver_view(false).unwrap();
        assert!(!file.exists());
        params.set_driver_view(true).unwrap();
        assert_eq!(fs::read(&file).unwrap(), b"1");
        // The device's own screen may remove it.
        fs::remove_file(&file).unwrap();
        params.set_driver_view(true).unwrap();
        assert_eq!(fs::read(&file).unwrap(), b"1");
        params.set_driver_view(false).unwrap();
        assert!(!file.exists());
        assert!(!params.road_enabled());
        fs::write(root.join("d/CarrotVisionEnabled"), "1").unwrap();
        assert!(params.road_enabled());
        fs::remove_dir_all(root).unwrap();
    }
}
