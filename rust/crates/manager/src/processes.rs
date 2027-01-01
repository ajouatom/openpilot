use crate::Error;
use openpilot_manager_catalog::{Descriptor, GpsPaths, Parameters, State};
use openpilot_process_supervision::{ManagedProcess, ProcessPolicy, ProcessState, StopOptions};

/// Catalog-order binding. A missing native implementation remains represented in
/// managerState and becomes an error if its predicate requests execution.
pub struct Entry {
    pub descriptor: Descriptor,
    pub process: Option<ManagedProcess>,
}
/// Programs that need files besides their own binary and that no drive needs.
/// Without such a file one of them stays away; any other program that is
/// missing ends the manager.
const OPTIONAL: [&str; 4] = [
    "carrot_cluster",
    "carrot_server",
    "webjoystick",
    "xiaoge_data",
];
pub struct Processes {
    pub entries: Vec<Entry>,
}
impl Processes {
    pub fn prepare(&self) {
        for entry in &self.entries {
            if let Some(process) = &entry.process {
                process.prepare();
            }
        }
    }
    pub fn ensure(
        &mut self,
        state: State,
        params: &mut impl Parameters,
        paths: &mut impl GpsPaths,
        ignore: &[String],
    ) -> Result<(), Error> {
        openpilot_process_supervision::crash::flush();
        let mut running = Vec::new();
        for (index, entry) in self.entries.iter_mut().enumerate() {
            if let Some(process) = &mut entry.process {
                if process.name() != entry.descriptor.name {
                    return Err(Error::Contract("bound process does not match catalog name"));
                }
                process.policy = ProcessPolicy {
                    enabled: entry.descriptor.enabled,
                    sigkill: entry.descriptor.sigkill,
                    restart_if_crash: entry.descriptor.restart_if_crash,
                };
                if process.has_process() && process.exit_code()?.is_some() {
                    process.stop(StopOptions {
                        block: false,
                        ..StopOptions::default()
                    })?;
                }
            }
            let wanted = entry.descriptor.enabled
                && !ignore.iter().any(|name| name == entry.descriptor.name)
                && entry.descriptor.predicate.evaluate(state, params, paths)?;
            if wanted {
                let Some(process) = entry.process.as_mut() else {
                    // installed.rs logged which file it is.
                    if OPTIONAL.contains(&entry.descriptor.name) {
                        continue;
                    }
                    return Err(Error::Unavailable(entry.descriptor.name.into()));
                };
                if entry.descriptor.restart_if_crash
                    && process.has_process()
                    && process.exit_code()?.is_some()
                {
                    process.restart()?;
                }
                running.push(index);
            } else if let Some(process) = &mut entry.process {
                process.stop(StopOptions {
                    block: false,
                    ..StopOptions::default()
                })?;
            }
        }
        for index in running {
            let process = self.entries[index]
                .process
                .as_mut()
                .ok_or(Error::Contract("selected process missing"))?;
            process.start()?;
        }
        Ok(())
    }
    pub fn stop(&mut self, block: bool) -> Result<(), Error> {
        for entry in &mut self.entries {
            if let Some(process) = &mut entry.process {
                process.stop(StopOptions {
                    block,
                    ..StopOptions::default()
                })?;
            }
        }
        Ok(())
    }

    pub fn stop_named(&mut self, name: &str) -> Result<(), Error> {
        let entry = self
            .entries
            .iter_mut()
            .find(|entry| entry.descriptor.name == name)
            .ok_or_else(|| Error::Unavailable(name.into()))?;
        if let Some(process) = &mut entry.process {
            process.stop(StopOptions {
                block: true,
                ..StopOptions::default()
            })?;
        }
        Ok(())
    }
    pub fn states(&mut self) -> Result<Vec<ProcessState>, Error> {
        self.entries
            .iter_mut()
            .map(|entry| match &mut entry.process {
                Some(process) => Ok(process.state()?),
                None => Ok(ProcessState {
                    name: entry.descriptor.name.into(),
                    pid: 0,
                    running: false,
                    should_be_running: false,
                    exit_code: 0,
                }),
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_manager_catalog::{catalog, ImportConfig, SystemGpsPaths};

    #[test]
    fn only_a_missing_program_that_driving_needs_ends_the_manager() {
        let root = tempfile::tempdir().unwrap();
        let mut params = openpilot_params::Params::open(root.path(), "d").unwrap();
        params.put("ClusterHud", b"1").unwrap();
        params.put("ShareData", b"1").unwrap();
        let entries = catalog(ImportConfig {
            pc: false,
            tici: true,
            webcam: false,
            carrot_web_external: false,
            darwin: false,
            bodyteleop_available: false,
            comma_connect: false,
        });
        let missing = |name: &str| Entry {
            descriptor: *entries.iter().find(|entry| entry.name == name).unwrap(),
            process: None,
        };
        let state = State {
            started: true,
            not_car: false,
        };
        let mut processes = Processes {
            entries: ["carrot_cluster", "carrot_server", "xiaoge_data"]
                .map(missing)
                .into(),
        };
        processes
            .ensure(state, &mut params, &mut SystemGpsPaths, &[])
            .unwrap();
        processes.entries.push(missing("controlsd"));
        let error = processes.ensure(state, &mut params, &mut SystemGpsPaths, &[]);
        assert!(matches!(error, Err(Error::Unavailable(name)) if name == "controlsd"));
    }
}
