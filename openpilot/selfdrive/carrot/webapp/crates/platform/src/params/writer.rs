use super::{
    LANGUAGE_KEY, MAX_SETTING_INT, MAX_SETTING_TEXT, Params, WriteError,
    storage::{lock, replace},
    valid_key, valid_setting_text,
};
use crate::{Directory, ReadError, transfer::Staged};
use std::fs::File;
use std::io::Write;
use std::path::Path;

/// Hold the native Params lock across the caller's
/// revision check, each independent replacement and the final snapshot.
pub struct SettingsWriter {
    pub(super) root: Directory,
    params: Params,
    _lock: File,
}

impl SettingsWriter {
    pub fn open(root: &Path, prefix: &str) -> Result<Self, WriteError> {
        let directory = Directory::open(root)?;
        let lock = lock(&directory)?;
        let params = Params::namespace(&directory, root, prefix)?;
        Ok(Self {
            root: directory,
            params,
            _lock: lock,
        })
    }

    pub fn set_updater_target(&self, branch: &str) -> Result<(), WriteError> {
        if branch.is_empty() || branch.chars().any(char::is_control) {
            return Err(WriteError::Forbidden);
        }
        let key = "UpdaterTargetBranch";
        replace(&self.root, &self.params.0, key, branch)?;
        if self.params.value(key, branch.len() as u64)? != branch.as_bytes() {
            return Err(WriteError::Unavailable);
        }
        Ok(())
    }

    pub fn params(&self) -> &Params {
        &self.params
    }

    /// Direct edits use the active vehicle catalog, independently of profile membership.
    pub fn put_setting(&self, key: &str, value: &str) -> Result<(), WriteError> {
        validate(key, value)?;
        if key == LANGUAGE_KEY {
            self.params.setting_text(key)?;
        } else {
            self.params.setting_int(key)?;
        }
        let size = value.len() as u64;
        replace(&self.root, &self.params.0, key, value)?;
        if self.params.value(key, size)? != value.as_bytes() {
            return Err(WriteError::Unavailable);
        }
        Ok(())
    }
}

fn validate(key: &str, value: &str) -> Result<(), WriteError> {
    if !valid_key(key) || key == "DriverMonitoringEnabled" {
        return Err(WriteError::Forbidden);
    }
    let size = value.len() as u64;
    if key == LANGUAGE_KEY {
        if size > MAX_SETTING_TEXT || !valid_setting_text(value) {
            return Err(WriteError::Forbidden);
        }
    } else if size > MAX_SETTING_INT || value.parse::<i64>().is_err() {
        return Err(WriteError::Forbidden);
    }
    Ok(())
}

/// Keep staging outside the native namespace and outside its exclusive lock.
pub struct SettingsBatch<'a> {
    root: Directory,
    path: &'a Path,
    prefix: &'a str,
}

pub struct PreparedSettings<'a> {
    files: Vec<Staged<'a>>,
}

impl<'a> SettingsBatch<'a> {
    pub fn open(path: &'a Path, prefix: &'a str) -> Result<Self, WriteError> {
        Ok(Self {
            root: Directory::open(path)?,
            path,
            prefix,
        })
    }

    pub fn prepare_profile<'b>(
        &'b self,
        values: &'b [(String, String)],
    ) -> Result<(SettingsWriter, PreparedSettings<'b>), WriteError> {
        if values
            .iter()
            .any(|(key, _)| key == "NNFF" || super::BACKUP_EXCLUDED.contains(&key.as_str()))
        {
            return Err(WriteError::Forbidden);
        }
        self.prepare(values)
    }

    /// The caller selects changed, catalog-validated keys. On any staging
    /// error discard the temporary files before touching the visible values.
    pub fn prepare<'b>(
        &'b self,
        values: &'b [(String, String)],
    ) -> Result<(SettingsWriter, PreparedSettings<'b>), WriteError> {
        let mut files = Vec::with_capacity(values.len());
        for (key, value) in values {
            validate(key, value)?;
            let mut pending = Staged::for_batch(&self.root, key).map_err(ReadError::from)?;
            pending
                .file
                .write_all(value.as_bytes())
                .map_err(ReadError::from)?;
            files.push(pending);
        }
        sync_files(&files).map_err(ReadError::from)?;
        let lock = lock(&self.root)?;
        let params = Params::namespace(&self.root, self.path, self.prefix)?;
        let writer = SettingsWriter {
            root: Directory(self.root.0.try_clone().map_err(ReadError::from)?),
            params,
            _lock: lock,
        };
        Ok((writer, PreparedSettings { files }))
    }
}

// Bound the number of concurrent flushes independently of the selection size.
fn sync_files(files: &[Staged<'_>]) -> std::io::Result<()> {
    const WORKERS: usize = 4;
    if files.len() <= 1 {
        return files.iter().try_for_each(|entry| entry.file.sync_all());
    }
    std::thread::scope(|scope| {
        let mut handles = Vec::new();
        for group in files.chunks(files.len().div_ceil(WORKERS)) {
            handles.push(std::thread::Builder::new().spawn_scoped(scope, move || {
                group.iter().try_for_each(|entry| entry.file.sync_all())
            })?);
        }
        for handle in handles {
            handle
                .join()
                .map_err(|_| std::io::Error::other("settings sync"))??;
        }
        Ok(())
    })
}

impl PreparedSettings<'_> {
    /// Revalidate the preview under the lock first. Independent rename failures
    /// are identified by readback. Report directory sync failure separately.
    pub fn publish(self, writer: &SettingsWriter) -> Result<(), WriteError> {
        let namespace = &writer.params.0;
        for staged in self.files {
            if writer.params.setting_with_version(staged.name).is_ok() {
                let _ = staged.move_to(namespace);
            }
        }
        namespace.0.sync_all().map_err(ReadError::from)?;
        Ok(())
    }
}
