use super::{
    MAX_SETTING_TEXT, Params, ReadError, WriteError,
    storage::{lock, replace},
};
use rustix::fs::{AtFlags, unlinkat};

const KEY: &str = "ObdBleAddress";
const CAR: &str = "CarAudioAddress";
const SOUND: &str = "VirtualShiftOutput";

fn normalize(value: &str) -> Option<String> {
    let address = value.to_ascii_uppercase();
    (address.is_empty() || Params::valid_bluetooth_address(&address)).then_some(address)
}

impl Params {
    /// Canonical Bluetooth device address used by BlueZ and the HID daemon.
    pub fn valid_bluetooth_address(address: &str) -> bool {
        address.len() == 17
            && address.bytes().enumerate().all(|(index, byte)| {
                if index % 3 == 2 {
                    byte == b':'
                } else {
                    byte.is_ascii_digit() || (b'A'..=b'F').contains(&byte)
                }
            })
    }

    // Distinguish a legacy empty file from an absent key when clearing.
    fn stored_address(&self, key: &str) -> Result<Option<String>, ReadError> {
        let bytes = match self.value(key, MAX_SETTING_TEXT) {
            Ok(bytes) => bytes,
            Err(ReadError::MissingKey) => return Ok(None),
            Err(error) => return Err(error),
        };
        let value = std::str::from_utf8(&bytes).map_err(|_| ReadError::Malformed)?;
        normalize(value.trim())
            .map(Some)
            .ok_or(ReadError::Malformed)
    }

    pub fn obd_address(&self) -> Result<String, ReadError> {
        Ok(self.stored_address(KEY)?.unwrap_or_default())
    }

    pub fn obd_onroad(&self) -> Result<bool, ReadError> {
        match self.value("IsOnroad", 32).as_deref() {
            Ok(b"0") | Err(ReadError::MissingKey) => Ok(false),
            Ok(b"1") => Ok(true),
            Ok(_) => Err(ReadError::Malformed),
            Err(error) => Err(*error),
        }
    }

    pub fn select_obd(&self, previous: &str, address: &str) -> Result<(), WriteError> {
        let previous = normalize(previous).ok_or(WriteError::Forbidden)?;
        let address = normalize(address).ok_or(WriteError::Forbidden)?;
        let _guard = lock(&self.1)?;
        let current = self.stored_address(KEY)?;
        if current.as_deref().unwrap_or_default() != previous {
            return Err(WriteError::Conflict);
        }
        if address.is_empty() {
            return if current.is_some() {
                self.remove_address(KEY)
            } else {
                Ok(())
            };
        }
        if address != previous {
            replace(&self.1, &self.0, KEY, &address)?;
            if self.obd_address()? != address {
                return Err(WriteError::Conflict);
            }
        }
        Ok(())
    }

    /// Bluetooth Forget may finish after the user has selected another dongle.
    pub fn clear_obd_if_selected(&self, address: &str) -> Result<(), WriteError> {
        let address = normalize(address)
            .filter(|a| !a.is_empty())
            .ok_or(WriteError::Forbidden)?;
        let _guard = lock(&self.1)?;
        if self.obd_address()? == address {
            self.remove_address(KEY)?;
        }
        Ok(())
    }

    /// The same for the car speaker. Without its car the engine sound comes back to the comma.
    pub fn clear_car_if_selected(&self, address: &str) -> Result<(), WriteError> {
        let _guard = lock(&self.1)?;
        if self.stored_address(CAR)?.as_deref() == Some(address) {
            self.remove_address(CAR)?;
            if self.value(SOUND, 32).as_deref() == Ok(b"1") {
                replace(&self.1, &self.0, SOUND, "0")?;
            }
        }
        Ok(())
    }

    fn remove_address(&self, key: &str) -> Result<(), WriteError> {
        let Self(namespace, ..) = self;
        unlinkat(&namespace.0, key, AtFlags::empty()).map_err(ReadError::from)?;
        namespace.0.sync_all().map_err(ReadError::from)?;
        if self.stored_address(key)?.is_some() {
            return Err(WriteError::Conflict);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        fs,
        os::unix::fs::{MetadataExt, symlink},
        path::PathBuf,
    };

    const A: &str = "AA:BB:CC:DD:EE:01";
    const B: &str = "AA:BB:CC:DD:EE:02";

    struct Trial(PathBuf);

    impl Trial {
        fn new() -> Self {
            let root =
                std::env::temp_dir().join(format!("carrot-obd-{:016x}", getrandom::u64().unwrap()));
            fs::create_dir(&root).unwrap();
            fs::create_dir(root.join("active")).unwrap();
            symlink(root.join("active"), root.join("d")).unwrap();
            Self(root)
        }
    }

    impl Drop for Trial {
        fn drop(&mut self) {
            fs::remove_dir_all(&self.0).unwrap();
        }
    }

    #[test]
    fn selection_is_idempotent_and_forget_only_removes_the_same_dongle() {
        let trial = Trial::new();
        let params = Params::open(&trial.0, "d").unwrap();
        let key = trial.0.join("active").join(KEY);
        assert_eq!(params.obd_address().unwrap(), "");
        params.select_obd("", &A.to_ascii_lowercase()).unwrap();
        assert_eq!(fs::read_to_string(&key).unwrap(), A);
        let inode = fs::metadata(&key).unwrap().ino();
        params.select_obd(A, A).unwrap();
        assert_eq!(fs::metadata(&key).unwrap().ino(), inode);
        params.select_obd(A, B).unwrap();
        assert_eq!(params.select_obd(A, ""), Err(WriteError::Conflict));
        params.clear_obd_if_selected(A).unwrap();
        assert_eq!(params.obd_address().unwrap(), B);
        params
            .clear_obd_if_selected(&B.to_ascii_lowercase())
            .unwrap();
        assert!(!key.exists());
        params.select_obd("", "").unwrap();
        fs::write(&key, "").unwrap();
        params.select_obd("", "").unwrap();
        assert!(!key.exists());
    }

    #[test]
    fn forgetting_the_car_brings_the_sound_back_unless_a_phone_plays_it() {
        let trial = Trial::new();
        let params = Params::open(&trial.0, "d").unwrap();
        let (car, sound) = (
            trial.0.join("active").join(CAR),
            trial.0.join("active").join(SOUND),
        );
        params.clear_car_if_selected(A).unwrap();
        for (output, after) in [("1", "0"), ("2", "2")] {
            fs::write(&car, A).unwrap();
            fs::write(&sound, output).unwrap();
            params.clear_car_if_selected(B).unwrap();
            assert!(car.exists() && fs::read_to_string(&sound).unwrap() == output);
            params.clear_car_if_selected(A).unwrap();
            assert!(!car.exists() && fs::read_to_string(&sound).unwrap() == after);
        }
    }

    #[test]
    fn native_change_while_waiting_for_lock_is_not_overwritten() {
        let trial = Trial::new();
        let params = Params::open(&trial.0, "d").unwrap();
        let held = lock(&params.1).unwrap();
        let key = trial.0.join("active").join(KEY);
        let writer = std::thread::spawn(move || {
            std::thread::sleep(std::time::Duration::from_millis(25));
            fs::write(key, A.to_ascii_lowercase()).unwrap();
            drop(held);
        });
        let result = params.select_obd("", B);
        writer.join().unwrap();
        assert_eq!(result, Err(WriteError::Conflict));
        assert_eq!(params.obd_address().unwrap(), A);
        params.select_obd(A, "").unwrap();
        assert!(!trial.0.join("active").join(KEY).exists());
    }

    #[test]
    fn rejects_invalid_addresses_and_symlinks_and_reads_native_onroad_flag() {
        let trial = Trial::new();
        let params = Params::open(&trial.0, "d").unwrap();
        let dir = trial.0.join("active");
        assert!(Params::valid_bluetooth_address(A));
        assert!(!Params::valid_bluetooth_address(&A.to_ascii_lowercase()));
        for value in ["AA:BB:CC:DD:EE:GG", "AA-BB-CC-DD-EE-FF", "A", " "] {
            assert_eq!(params.select_obd("", value), Err(WriteError::Forbidden));
        }
        fs::write(dir.join("other"), A).unwrap();
        symlink("other", dir.join(KEY)).unwrap();
        assert_eq!(params.obd_address(), Err(ReadError::InvalidPath));
        assert_eq!(params.select_obd(A, B), Err(WriteError::Unavailable));
        assert_eq!(
            params.clear_obd_if_selected(A),
            Err(WriteError::Unavailable)
        );
        assert!(dir.join(KEY).is_symlink());
        assert_eq!(fs::read_to_string(dir.join("other")).unwrap(), A);
        let onroad = dir.join("IsOnroad");
        assert_eq!(params.obd_onroad(), Ok(false));
        for (raw, expected) in [
            ("1", Ok(true)),
            ("0", Ok(false)),
            ("true", Err(ReadError::Malformed)),
        ] {
            fs::write(&onroad, raw).unwrap();
            assert_eq!(params.obd_onroad(), expected);
        }
    }
}
