//! Tells the phone of the owner where the recovery page is.
use crate::upload::webhook::unmask;
use carrot_platform::Params;
use carrot_protocol::{
    ErrorCode,
    recovery::{PushState, RecoveryPush},
};
use serde_json::{Value, json};
use std::{
    env, fs,
    io::{self, ErrorKind::AlreadyExists},
    net::Ipv4Addr,
    path::PathBuf,
    time::Duration,
};

/// The server of the phone app, unless the host names another one.
/// The mask only keeps the address out of plain-text scans. It is no secret.
const SERVER: &str = "CxUGAhxOAl8WBBhNCx0fBhpGGUZGXE0NGwQKW18VBRwaFw";
const MASK: &[u8] = b"carrot-push";
const TIMEOUT: Duration = Duration::from_secs(4);
const RESPONSE_LIMIT: u64 = 16 * 1024;
/// Gone after a restart of the device, and never written before a notice was accepted.
const SENT: &str = "/tmp/carrot_recovery_push";

/// Without a server nothing is ever sent.
#[derive(Default)]
pub(crate) struct Push {
    server: Option<String>,
    token: Option<String>,
    address: Option<(Ipv4Addr, u16)>,
    sent: PathBuf,
}

fn variable(name: &str) -> Option<String> {
    let value = env::var(name).ok()?;
    let value = value.trim();
    (!value.is_empty()).then(|| value.to_owned())
}

fn failed(error: impl std::fmt::Debug) -> ErrorCode {
    eprintln!("the notice setting was not saved: {error:?}");
    ErrorCode::Unavailable
}

impl Push {
    pub fn device(address: (Ipv4Addr, u16)) -> Self {
        Self {
            server: variable("CWEB_PUSH_REPORT_URL").or_else(|| unmask(SERVER, MASK)),
            token: variable("CWP_REPORT_TOKEN"),
            address: Some(address),
            sent: SENT.into(),
        }
    }

    fn post(&self, path: &str, body: &Value) -> Option<Value> {
        let server = self.server.as_deref()?;
        let server = server
            .strip_suffix("/report")
            .unwrap_or(server.trim_end_matches('/'));
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .proxy(None)
            .max_redirects(0)
            .timeout_global(Some(TIMEOUT))
            .build()
            .into();
        let mut request = agent
            .post(format!("{server}{path}"))
            .header("Content-Type", "application/json")
            .header("User-Agent", "CarrotRecovery/3.0");
        if let Some(token) = &self.token {
            request = request.header("Authorization", format!("Bearer {token}"));
        }
        let bytes = request
            .send(body.to_string().as_bytes())
            .ok()?
            .into_body()
            .into_with_config()
            .limit(RESPONSE_LIMIT)
            .read_to_vec()
            .ok()?;
        serde_json::from_slice(&bytes)
            .ok()
            .filter(|answer: &Value| answer["ok"] == true)
    }

    pub fn status(&self, params: &Params) -> Result<RecoveryPush, ErrorCode> {
        let mut enabled = params.recovery_push().map_err(|_| ErrorCode::Unavailable)?;
        // A device without an identity cannot belong to a phone.
        let answer = params
            .popular_device_id()
            .map(|id| self.post("/recovery/status", &json!({"deviceId": id})));
        let state = match answer {
            None => PushState::Unregistered,
            Some(None) => PushState::Unavailable,
            Some(Some(answer)) if answer["registered"] == true => PushState::Ready,
            Some(Some(_)) => PushState::Unregistered,
        };
        if enabled && state == PushState::Unregistered {
            params.set_recovery_push(false).map_err(failed)?;
            enabled = false;
        }
        Ok(RecoveryPush { enabled, state })
    }

    /// The phone can always be left alone, but only a registered one can be asked for.
    pub fn save(&self, params: &Params, enabled: bool) -> Result<RecoveryPush, ErrorCode> {
        let mut status = self.status(params)?;
        if !enabled || status.state == PushState::Ready {
            params.set_recovery_push(enabled).map_err(failed)?;
            status.enabled = enabled;
        }
        Ok(status)
    }

    /// One notice for each start of the device. True when there is nothing left to do.
    pub fn started(&self, params: &Params) -> bool {
        let Some((ip, port)) = self.address else {
            return true;
        };
        if self.sent.exists() || !params.recovery_push().unwrap_or(false) {
            return true;
        }
        let Some(id) = params.popular_device_id() else {
            return true;
        };
        let body = json!({"deviceId": id, "ip": ip, "port": port});
        let Some(answer) = self.post("/recovery/boot", &body) else {
            return false;
        };
        if answer["registered"] != true {
            let _ = params.set_recovery_push(false).map_err(failed);
        }
        if let Err(error) = self.mark() {
            eprintln!("the notice may be sent again: {error}");
        }
        true
    }

    fn mark(&self) -> io::Result<()> {
        match fs::File::create_new(&self.sent) {
            Err(error) if error.kind() != AlreadyExists => Err(error),
            _ => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::{
        io::{Read, Write},
        net::TcpListener,
        thread,
    };

    /// Answers each request in turn and returns what was asked.
    fn server(answers: Vec<&'static str>) -> (String, thread::JoinHandle<Vec<String>>) {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/report", listener.local_addr().unwrap());
        let served = thread::spawn(move || {
            let answer = |body: &str| {
                let (mut stream, _) = listener.accept().unwrap();
                let mut request = Vec::new();
                while !request.ends_with(b"}") {
                    let mut part = [0; 1024];
                    let read = stream.read(&mut part).unwrap();
                    request.extend_from_slice(&part[..read]);
                }
                let length = body.len();
                write!(
                    stream,
                    "HTTP/1.1 200 OK\r\nContent-Length: {length}\r\nConnection: close\r\n\r\n{body}"
                )
                .unwrap();
                String::from_utf8(request).unwrap()
            };
            answers.into_iter().map(answer).collect()
        });
        (url, served)
    }

    #[test]
    fn a_registered_phone_hears_of_each_start_once() {
        assert!(unmask(SERVER, MASK).is_some_and(|url| {
            url.starts_with("https://") && url.ends_with("/report") && url.is_ascii()
        }));
        let root = env::temp_dir().join(format!("cw-push-{}", getrandom::u64().unwrap()));
        fs::create_dir_all(root.join("d")).unwrap();
        let params = Params::open(&root, "d").unwrap();
        let mut push = Push {
            address: Some((Ipv4Addr::new(192, 0, 2, 10), 6999)),
            sent: root.join("sent"),
            ..Push::default()
        };
        // Without an identity or a server nobody is asked.
        assert_eq!(push.status(&params).unwrap().state, PushState::Unregistered);
        fs::write(root.join("d/DongleId"), "TESTDEVICE01").unwrap();
        assert_eq!(push.status(&params).unwrap().state, PushState::Unavailable);
        assert!(!push.save(&params, true).unwrap().enabled);
        assert!(push.started(&params));

        let known = r#"{"ok":true,"registered":true}"#;
        let unknown = r#"{"ok":true,"registered":false}"#;
        let (url, asked) = server(vec![known, r#"{"ok":false}"#, known, unknown]);
        push.server = Some(url);
        assert!(push.save(&params, true).unwrap().enabled);
        assert!(params.recovery_push().unwrap());
        assert!(!push.started(&params));
        assert!(push.started(&params));
        assert!(push.started(&params));
        // The phone removed the device.
        assert!(!push.status(&params).unwrap().enabled);
        assert!(!params.recovery_push().unwrap());
        let asked = asked.join().unwrap();
        assert!(asked[0].starts_with("POST /recovery/status "));
        assert!(asked[2].starts_with("POST /recovery/boot "));
        assert!(asked[2].contains(r#""ip":"192.0.2.10","port":6999"#));
        fs::remove_dir_all(root).unwrap();
    }
}
