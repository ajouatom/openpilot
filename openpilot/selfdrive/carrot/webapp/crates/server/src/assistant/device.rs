//! A private, lazy pipe to the existing Python controller and Tools dispatcher.
//! No TCP listener, command line credentials, shell or retry after a lost write.
use super::{Role, grants, permissions, valid_token};
use carrot_protocol::{
    ErrorCode::{self, Forbidden, InvalidRequest, Unavailable},
    assistant::{
        execution::AssistantResult,
        permission::{AssistantBlock, AssistantCommand, AssistantPermissionReply as Reply},
    },
};
use serde_json::{Value, json};
use std::{
    io::{self, BufRead, BufReader, Read, Write},
    os::{fd::OwnedFd, unix::net::UnixStream},
    path::{Path, PathBuf},
    process::{Child, Command, Stdio},
    sync::Mutex,
    time::Duration,
};

pub(crate) struct Device {
    repository: PathBuf,
    worker: Mutex<Option<Worker>>,
}

struct Worker {
    child: Child,
    socket: UnixStream,
}

impl Drop for Worker {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

impl Worker {
    fn start(repository: &Path) -> io::Result<Self> {
        let (socket, peer) = UnixStream::pair()?;
        socket.set_read_timeout(Some(Duration::from_secs(6)))?;
        socket.set_write_timeout(Some(Duration::from_secs(1)))?;
        let child = Command::new("python3")
            .current_dir(repository)
            .env("PYTHONPATH", repository)
            .env("CARROT_DATA_DIR", "/data/carrot")
            .args(["-m", "openpilot.selfdrive.carrot.server.assistant_worker"])
            .stdin(Stdio::from(OwnedFd::from(peer)))
            .stdout(Stdio::null())
            .spawn()?;
        Ok(Self { child, socket })
    }

    fn exchange(&mut self, request: &Value) -> io::Result<Value> {
        let mut bytes = serde_json::to_vec(request)?;
        if bytes.len() > 8192 {
            return Err(io::ErrorKind::InvalidInput.into());
        }
        bytes.push(b'\n');
        self.socket.write_all(&bytes)?;
        let mut line = Vec::new();
        BufReader::new((&self.socket).take(8192)).read_until(b'\n', &mut line)?;
        if line.last() != Some(&b'\n') {
            return Err(io::ErrorKind::UnexpectedEof.into());
        }
        Ok(serde_json::from_slice(&line)?)
    }
}

impl Device {
    pub(crate) fn new(repository: PathBuf) -> Self {
        Self {
            repository,
            worker: Mutex::default(),
        }
    }

    // Caller holds the host's command lock across checks, IPC and permission changes.
    pub(crate) fn run(
        &self,
        root: &Path,
        origin: &str,
        role: Role,
        token: &str,
        command: Option<&AssistantCommand>,
    ) -> Result<Reply, ErrorCode> {
        if !grants::local_origin(origin) || !grants::authorized(root, origin, role, token)? {
            return Err(Forbidden);
        }
        let channel = match role {
            Role::Drive => "drive",
            Role::Tools if command.is_some() => "tools",
            _ => return Err(InvalidRequest),
        };
        if let Some(command) = command {
            let ttl = command.expires_at.saturating_sub(permissions::now_ms()?);
            if !valid_token(&command.id) || ttl > if role == Role::Drive { 5000 } else { 30000 } {
                return Err(InvalidRequest);
            }
            if ttl == 0 {
                return Ok(Reply::Blocked {
                    reason: AssistantBlock::Expired,
                });
            }
        }
        let mut slot = self.worker.lock().map_err(|_| Unavailable)?;
        if slot.is_none() {
            *slot = Some(Worker::start(&self.repository).map_err(|_| Unavailable)?);
        }
        let request = json!({"channel":channel,"origin":origin,"token":token,"command":command});
        let value = match slot.as_mut().ok_or(Unavailable)?.exchange(&request) {
            Ok(value) => value,
            Err(_) => {
                *slot = None;
                return Err(Unavailable);
            }
        };
        decode(role, command, value)
    }
}

fn decode(role: Role, command: Option<&AssistantCommand>, data: Value) -> Result<Reply, ErrorCode> {
    let status = data["status"].as_str().ok_or(Unavailable)?;
    match status {
        "forbidden" => return Err(Forbidden),
        "invalid" => return Err(InvalidRequest),
        "unavailable" => {
            return Ok(Reply::Blocked {
                reason: if command.is_none() {
                    AssistantBlock::SpeedUnavailable
                } else {
                    AssistantBlock::StateUnavailable
                },
            });
        }
        _ => {}
    }
    if role == Role::Tools {
        let result: AssistantResult = serde_json::from_value(data).map_err(|_| Unavailable)?;
        return Ok(super::execution::result(result));
    }
    if let Some(command) = command {
        if data["id"] != command.id
            || !matches!(
                status,
                "waiting"
                    | "running"
                    | "applied"
                    | "unchanged"
                    | "completed"
                    | "rejected"
                    | "expired"
                    | "interrupted"
                    | "unverified"
                    | "cancelled"
            )
        {
            return Err(Unavailable);
        }
        return Ok(Reply::Drive {
            id: command.id.clone(),
            state: status.to_owned(),
            reason: data["reason"]
                .as_str()
                .map(|reason| reason.chars().take(240).collect()),
            direction: data["direction"]
                .as_str()
                .filter(|d| matches!(*d, "left" | "right"))
                .map(str::to_owned),
            previous: data["previous"].as_f64(),
            current: data["current"].as_f64(),
            unit: data["unit"]
                .as_str()
                .filter(|u| *u == "gap_level")
                .map(str::to_owned),
        });
    }
    let sample_age_ms = data["sample_age_ms"]
        .as_u64()
        .filter(|v| *v <= 1000)
        .ok_or(Unavailable)?;
    let vehicle_speed_kph = data["vehicle_speed_kph"].as_f64();
    let set_speed_kph = data["set_speed_kph"]
        .as_f64()
        .filter(|v| *v > 0. && *v < 255.);
    if status != "ok" || (vehicle_speed_kph.is_none() && set_speed_kph.is_none()) {
        return Err(Unavailable);
    }
    Ok(Reply::Speeds {
        vehicle_speed_kph,
        set_speed_kph,
        sample_age_ms,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn speed_samples_and_controller_receipts_are_distinct() {
        let sample =
            json!({"status":"ok","sample_age_ms":40,"vehicle_speed_kph":0.0,"set_speed_kph":null});
        assert!(matches!(
            decode(Role::Drive, None, sample.clone()),
            Ok(Reply::Speeds {
                set_speed_kph: None,
                ..
            })
        ));
        let mut stale = sample;
        stale["sample_age_ms"] = json!(1001);
        assert!(decode(Role::Drive, None, stale).is_err());
        let id = "x".repeat(43);
        let command: AssistantCommand = serde_json::from_value(
            json!({"id": id, "expires_at":1,"operation":"execute","action":"lane_left"}),
        )
        .unwrap();
        assert!(
            decode(
                Role::Drive,
                Some(&command),
                json!({"id":"wrong","status":"completed"})
            )
            .is_err()
        );
        assert!(
            matches!(decode(Role::Drive,Some(&command),json!({"id":id,"status":"waiting"})), Ok(Reply::Drive {state,..}) if state=="waiting")
        );
    }
}
