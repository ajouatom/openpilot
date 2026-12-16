//! Jetson creates an ORT session even on a disk cache hit. Keep both LOAD
//! and the final upload chunk out of the driving session.
use super::{Client, Transport};
use crate::{aux, Deadline, Error};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    collections::HashSet,
    fs::{self, File},
    io::{Read, Seek},
    path::{Path, PathBuf},
    time::Duration,
};

struct Model<'a> {
    key: &'a str,
    name: &'a str,
    sha: &'a str,
    size: u64,
}

// The two files in device-inputs/recog. Never send arbitrary data from a
// replaced asset or use a filename as proof of a prepared model.
const MODELS: [Model<'static>; 2] = [
    Model {
        key: "OnnxRoadEnabled",
        name: "carrot_lane_v2.onnx",
        sha: "8262ef96bd1d95c9df9e8eb52b6981554932cebb5c242553d76fd2708c03dac3",
        size: 45_243_393,
    },
    Model {
        key: "OnnxObstacleEnabled",
        name: "carrot_obst_v3.onnx",
        sha: "c15821e38e56f98fecfbdbd73ab7ee90a49df9fe7ee3a3d1b63f922a2193ea53",
        size: 64_707_249,
    },
];

impl Model<'_> {
    fn enabled(&self, params: &Path) -> bool {
        let on = |key: &str| fs::read(params.join(key)).is_ok_and(|v| v.as_slice() == b"1");
        on("ShareData") && on(self.key)
    }

    fn verified(&self, dir: &Path, allowed: impl Fn() -> bool, buf: &mut [u8]) -> Option<File> {
        let path = dir.join(self.name);
        let meta = path.symlink_metadata().ok()?;
        if !meta.is_file() || meta.len() != self.size {
            return None;
        }
        let mut file = File::open(path).ok()?;
        let mut hash = Sha256::new();
        let mut left = self.size;
        while left > 0 {
            if !allowed() {
                return None;
            }
            let n = left.min(buf.len() as u64) as usize;
            file.read_exact(&mut buf[..n]).ok()?;
            hash.update(&buf[..n]);
            left -= n as u64;
        }
        if format!("{:x}", hash.finalize()) != self.sha || file.metadata().ok()?.len() != self.size
        {
            return None;
        }
        file.rewind().ok()?;
        Some(file)
    }
}

#[derive(Default)]
pub(super) struct Session {
    ready: [Option<Vec<u8>>; MODELS.len()],
    // CHUNK and STATE carry no size. Only allow them for models admitted
    // through an ordinary small LOAD on this same USB connection.
    small: HashSet<String>,
}

impl Session {
    pub(super) fn accepts_state(&self, payload: &[u8]) -> bool {
        aux::decode(payload).is_ok_and(|(head, _)| {
            head["sha256"]
                .as_str()
                .is_some_and(|sha| self.small.contains(sha))
        })
    }

    /// None leaves the message on the ordinary scheduler. Never forward a
    /// malformed transfer, even if it came from our own hub.
    pub(super) fn local_reply(&mut self, kind: u16, payload: &[u8]) -> Option<Vec<u8>> {
        if !matches!(kind, aux::MSG_LOAD | aux::MSG_CHUNK) {
            return None;
        }
        let Ok((head, _)) = aux::decode(payload) else {
            return Some(Vec::new());
        };
        let Some(sha) = head["sha256"].as_str() else {
            return Some(Vec::new());
        };
        if kind == aux::MSG_LOAD {
            let size = head["nbytes"].as_u64();
            if let Some(i) = MODELS.iter().position(|m| m.sha == sha) {
                if let Some(ready) = self.ready[i]
                    .as_ref()
                    .filter(|_| size == Some(MODELS[i].size))
                {
                    return Some(ready.clone());
                }
            } else if size.is_some_and(|n| n > 0 && n < (40 << 20)) {
                // Keep StripNet, BSD and YOLOX on the normal slot scheduler.
                self.small.insert(sha.to_owned());
                return None;
            }
        } else if self.small.contains(sha) {
            return None;
        }
        // Failed is session-local. Hub resets it on reconnect, whereas
        // loading would cause a LOAD retry every ten seconds.
        let state = json!({"sha256":sha,"state":"failed","detail":"front model deferred until parked USB reconnect"});
        Some(aux::encode(&state, &[]).unwrap_or_default())
    }
}

impl<T: Transport> Client<T> {
    pub(super) fn prepare_front(&mut self) -> Result<(), Error> {
        let root = std::env::var_os("OPENPILOT_BASEDIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| "/data/openpilot".into());
        let dir = root.join("openpilot/selfdrive/carrot/xiaoge/assets/recog");
        let params = Path::new("/data/params/d");
        let deadline = Deadline::after(Duration::from_secs(12))?;
        self.prepare_front_models(&MODELS, &dir, params, deadline)
    }

    fn prepare_front_models(
        &mut self,
        models: &[Model<'_>; MODELS.len()],
        dir: &Path,
        params: &Path,
        deadline: Deadline,
    ) -> Result<(), Error> {
        let mut session = Session::default();
        if self.require_upload().is_ok() {
            let enabled = models.each_ref().map(|model| model.enabled(params));
            for (i, model) in models.iter().enumerate() {
                if enabled[i] && self.require_upload().is_ok() && deadline.remaining().is_ok() {
                    session.ready[i] = self.prepare_one(model, dir, params, deadline)?;
                    if session.ready[i].is_none() {
                        eprintln!("jetlink: {} deferred until parked reconnect", model.name);
                    }
                }
            }
        }
        self.front = Some(session);
        self.require_setup()
    }

    fn prepare_one(
        &mut self,
        model: &Model<'_>,
        dir: &Path,
        params: &Path,
        deadline: Deadline,
    ) -> Result<Option<Vec<u8>>, Error> {
        let allowed = |client: &Self| {
            model.enabled(params) && client.require_upload().is_ok() && deadline.remaining().is_ok()
        };
        let mut buf = vec![0; aux::CHUNK];
        let Some(mut file) = model.verified(dir, || allowed(self), &mut buf) else {
            return Ok(None);
        };
        let mut offset = 0;
        let mut kind = aux::MSG_LOAD;
        let mut payload = aux::encode(&json!({"sha256":model.sha,"nbytes":model.size}), &[])?;
        loop {
            // Do not start a frame without its full write allowance. A
            // failed write can be partial and requires USB resynchronization.
            if !allowed(self) {
                return Ok(None);
            }
            let write = Deadline::after(Duration::from_millis(250))?;
            if write.0 > deadline.0 {
                return Ok(None);
            }
            let sequence = self.send(kind, &payload, write)?;
            // Either write can start ORT. Losing permission stops new sends,
            // but warmup must wait for this exact request to finish.
            if kind == aux::MSG_LOAD || offset == model.size {
                let mut loading = false;
                loop {
                    self.require_setup()?;
                    deadline.remaining()?;
                    let poll = Deadline(deadline.0.min(crate::now_ns() + 100_000_000));
                    let msg = match self.transport.receive(poll) {
                        Err(Error::Deadline) => continue,
                        result => result?,
                    };
                    deadline.remaining()?;
                    if msg.header.kind == 14 {
                        return Err(Error::Contract("preparation peer error"));
                    }
                    if msg.header.kind == 13 {
                        let state = serde_json::from_slice(&msg.payload)?;
                        self.observe_hud(&state);
                        if let Some(session) = &self.session {
                            crate::selection::check_loaded(&session.spec, &state)?;
                        }
                    }
                    if msg.header.kind != aux::MSG_STATE {
                        continue;
                    }
                    if msg.header.sequence != sequence || msg.payload.len() > 4100 {
                        return Err(Error::Contract("unexpected front model reply"));
                    }
                    let (head, blob) = aux::decode(&msg.payload)?;
                    if head["sha256"] != model.sha || !blob.is_empty() {
                        return Err(Error::Contract("invalid front model reply"));
                    }
                    match head["state"].as_str() {
                        Some("ready") => return Ok(allowed(self).then_some(msg.payload)),
                        Some("failed") => return Ok(None),
                        Some("loading") => loading = true,
                        Some("need_upload") if kind == aux::MSG_LOAD && !loading => break,
                        _ => return Err(Error::Contract("unexpected front model state")),
                    }
                }
            }
            let count = (model.size - offset).min(aux::CHUNK as u64) as usize;
            if file.read_exact(&mut buf[..count]).is_err() {
                return Ok(None);
            }
            kind = aux::MSG_CHUNK;
            payload = aux::encode(
                &json!({"sha256":model.sha,"offset":offset}),
                &[&buf[..count]],
            )?;
            offset += count as u64;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{client::Message, wire::Header};
    use std::{
        collections::VecDeque,
        sync::{
            atomic::{AtomicBool, Ordering},
            Arc,
        },
    };

    #[derive(Default)]
    struct Wire {
        sent: Vec<Vec<u8>>,
        replies: VecDeque<Message>,
        after_send: Option<Box<dyn Fn(u32) + Send>>,
    }
    impl Transport for Wire {
        fn send(&mut self, bytes: &[u8], _: Deadline) -> Result<(), Error> {
            let header = Header::decode(bytes[..32].try_into().unwrap())?;
            assert_eq!(header.sequence as usize, self.sent.len() + 1);
            self.sent
                .push(bytes[32..32 + header.length as usize].to_vec());
            assert_eq!(
                header.kind,
                if header.sequence == 1 {
                    aux::MSG_LOAD
                } else {
                    aux::MSG_CHUNK
                }
            );
            if let Some(after_send) = &self.after_send {
                after_send(header.sequence);
            }
            Ok(())
        }
        fn receive(&mut self, deadline: Deadline) -> Result<Message, Error> {
            if let Some(msg) = self.replies.pop_front() {
                return Ok(msg);
            }
            std::thread::sleep(deadline.remaining()?);
            Err(Error::Deadline)
        }
        fn close(&mut self) {}
    }

    fn state(sequence: u32, sha: &str, state: &str) -> Message {
        let payload = aux::encode(
            &json!({"sha256":sha,"state":state,"device":"Jetson ORT CPU"}),
            &[],
        )
        .unwrap();
        Message {
            header: Header {
                kind: aux::MSG_STATE,
                sequence,
                flags: 0,
                length: payload.len() as u32,
                reserved: 0,
            },
            payload,
        }
    }

    fn fixture<'a>(dir: &Path, data: &[u8], sha: &'a str) -> (Client<Wire>, Model<'a>) {
        let model = Model {
            name: "fixture.onnx",
            key: MODELS[0].key,
            sha,
            size: data.len() as u64,
        };
        fs::write(dir.join(model.name), data).unwrap();
        fs::write(dir.join("ShareData"), b"1").unwrap();
        fs::write(dir.join(model.key), b"1").unwrap();
        let mut client = Client::app(Wire::default(), dir.to_owned());
        client.jetson_peer = true;
        client.app.as_mut().unwrap().parked = Arc::new(|| true);
        (client, model)
    }

    #[test]
    fn cached_and_cold_loads_require_matching_ready_and_exact_chunks() {
        let dir = tempfile::tempdir().unwrap();
        let data = vec![37; aux::CHUNK + 17];
        let sha = format!("{:x}", Sha256::digest(&data));
        for cold in [false, true] {
            let (mut client, model) = fixture(dir.path(), &data, &sha);
            let seq = if cold { 3 } else { 1 };
            if cold {
                client
                    .transport
                    .replies
                    .push_back(state(1, &sha, "need_upload"));
            }
            client
                .transport
                .replies
                .extend([state(seq, &sha, "loading"), state(seq, &sha, "ready")]);
            let reply = client
                .prepare_one(
                    &model,
                    dir.path(),
                    dir.path(),
                    Deadline::after(Duration::from_secs(2)).unwrap(),
                )
                .unwrap()
                .unwrap();
            assert_eq!(aux::decode(&reply).unwrap().0["device"], "Jetson ORT CPU");
            let sent = &client.transport.sent;
            assert_eq!(sent.len(), seq as usize);
            assert_eq!(
                aux::decode(&sent[0]).unwrap().0,
                json!({"sha256":sha,"nbytes":data.len()})
            );
            for (i, packet) in sent[1..].iter().enumerate() {
                let (head, chunk) = aux::decode(packet).unwrap();
                assert_eq!(head, json!({"sha256":sha,"offset":i*aux::CHUNK}));
                assert_eq!(chunk, data.chunks(aux::CHUNK).nth(i).unwrap());
            }
        }
    }

    #[test]
    fn opt_in_and_park_are_required_through_the_last_chunk() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path();
        let data = vec![7; aux::CHUNK + 1];
        let sha = format!("{:x}", Sha256::digest(&data));
        let (mut client, model) = fixture(path, &data, &sha);
        assert!(!MODELS[1].enabled(path));
        let prepare = |client: &mut Client<Wire>| {
            client
                .prepare_one(
                    &model,
                    path,
                    path,
                    Deadline::after(Duration::from_secs(2)).unwrap(),
                )
                .unwrap()
        };
        for key in ["ShareData", model.key] {
            fs::write(path.join(key), b"0").unwrap();
            assert!(prepare(&mut client).is_none());
            fs::write(path.join(key), b"1").unwrap();
        }
        fs::write(path.join(model.name), vec![8; data.len()]).unwrap();
        assert!(prepare(&mut client).is_none());
        fs::write(path.join(model.name), data).unwrap();
        let parked = Arc::new(AtomicBool::new(false));
        let p = parked.clone();
        client.transport.after_send = Some(Box::new(move |seq| {
            if seq == 2 {
                p.store(false, Ordering::Release);
            }
        }));
        let p = parked.clone();
        client.app.as_mut().unwrap().parked = Arc::new(move || p.load(Ordering::Acquire));
        assert!(prepare(&mut client).is_none());
        assert!(client.transport.sent.is_empty());
        parked.store(true, Ordering::Release);
        client
            .transport
            .replies
            .push_back(state(1, &sha, "need_upload"));
        assert!(prepare(&mut client).is_none());
        assert_eq!(client.transport.sent.len(), 2);
    }

    #[test]
    fn lost_permission_drains_load_or_final_chunk_before_warmup_without_sending_more() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path();
        let sha = format!("{:x}", Sha256::digest(b"test"));
        for (seq, terminal) in [
            (1, "need_upload"),
            (1, "ready"),
            (2, "ready"),
            (2, "failed"),
        ] {
            let (mut client, model) = fixture(path, b"test", &sha);
            let parked = Arc::new(AtomicBool::new(true));
            let p = parked.clone();
            client.app.as_mut().unwrap().parked = Arc::new(move || p.load(Ordering::Acquire));
            client.transport.after_send = Some(Box::new(move |sent| {
                if sent == seq {
                    parked.store(false, Ordering::Release);
                }
            }));
            let replies = &mut client.transport.replies;
            if seq == 2 {
                replies.push_back(state(1, &sha, "need_upload"));
            }
            if terminal != "need_upload" {
                replies.push_back(state(seq, &sha, "loading"));
            }
            replies.push_back(state(seq, &sha, terminal));
            let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            assert!(client
                .prepare_one(&model, path, path, deadline)
                .unwrap()
                .is_none());
            assert!(client.transport.replies.is_empty());
            assert_eq!(client.transport.sent.len(), seq as usize);
        }
    }

    #[test]
    fn loading_without_completion_blocks_warmup_even_after_opt_out() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path();
        let sha = format!("{:x}", Sha256::digest(b"test"));
        for seq in [1, 2] {
            let (mut client, model) = fixture(path, b"test", &sha);
            let key = path.join(model.key);
            client.transport.after_send = Some(Box::new(move |sent| {
                if sent == seq {
                    fs::write(&key, b"0").unwrap();
                }
            }));
            let replies = &mut client.transport.replies;
            if seq == 2 {
                replies.push_back(state(1, &sha, "need_upload"));
            }
            replies.push_back(state(seq, &sha, "loading"));
            let [_, other] = MODELS;
            let deadline = Deadline::after(Duration::from_millis(400)).unwrap();
            assert!(matches!(
                client.prepare_front_models(&[model, other], path, path, deadline),
                Err(Error::Deadline)
            ));
            assert!(client.front.is_none() && !client.ready);
            assert!(client.transport.replies.is_empty());
            assert_eq!(client.transport.sent.len(), seq as usize);
        }
    }

    #[test]
    fn only_matching_terminal_states_can_release_warmup() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path();
        let sha = format!("{:x}", Sha256::digest(b"test"));
        let (mut client, model) = fixture(path, b"test", &sha);
        client.transport.replies.push_back(state(1, &sha, "failed"));
        let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
        assert!(client
            .prepare_one(&model, path, path, deadline)
            .unwrap()
            .is_none());

        let mut peer_error = state(1, &sha, "failed");
        peer_error.header.kind = 14;
        let mut malformed = state(1, &sha, "ready");
        malformed.payload.push(1);
        for replies in [
            vec![peer_error],
            vec![malformed],
            vec![state(1, "other", "ready")],
            vec![state(0, &sha, "ready")],
            vec![state(1, &sha, "unknown")],
            vec![state(1, &sha, "loading"), state(1, &sha, "need_upload")],
            vec![state(1, &sha, "need_upload"), state(1, &sha, "failed")],
            vec![state(1, &sha, "need_upload"), state(2, &sha, "need_upload")],
        ] {
            let (mut client, model) = fixture(path, b"test", &sha);
            client.transport.replies.extend(replies);
            let [_, other] = MODELS;
            let deadline = Deadline::after(Duration::from_secs(2)).unwrap();
            assert!(matches!(
                client.prepare_front_models(&[model, other], path, path, deadline),
                Err(Error::Contract(_))
            ));
            assert!(client.front.is_none() && !client.ready);
        }
    }

    #[test]
    fn active_usb_never_reloads_front_or_accepts_late_state_but_passes_small_uploads() {
        let mut session = Session::default();
        let load =
            |sha: &str, size: u64| aux::encode(&json!({"sha256":sha,"nbytes":size}), &[]).unwrap();
        let chunk = |sha: &str| aux::encode(&json!({"sha256":sha,"offset":0}), &[b"data"]).unwrap();
        for (i, model) in MODELS.iter().enumerate() {
            let ready = state(1, model.sha, "ready").payload;
            let request = load(model.sha, model.size);
            let held = session.local_reply(aux::MSG_LOAD, &request).unwrap();
            assert_eq!(aux::decode(&held).unwrap().0["state"], "failed");
            assert!(!session.accepts_state(&ready));
            session.ready[i] = Some(ready.clone());
            assert_eq!(session.local_reply(aux::MSG_LOAD, &request), Some(ready));
            let held = session
                .local_reply(aux::MSG_LOAD, &load(model.sha, model.size + 1))
                .unwrap();
            assert_eq!(aux::decode(&held).unwrap().0["state"], "failed");
            assert!(session
                .local_reply(aux::MSG_CHUNK, &chunk(model.sha))
                .is_some());
        }
        for (sha, size) in [("bsd", 6 << 20), ("strip", 20_000)] {
            assert!(session.local_reply(aux::MSG_CHUNK, &chunk(sha)).is_some());
            assert!(session
                .local_reply(aux::MSG_LOAD, &load(sha, size))
                .is_none());
            assert!(session.accepts_state(&state(1, sha, "need_upload").payload));
            assert!(session.local_reply(aux::MSG_CHUNK, &chunk(sha)).is_none());
        }
        assert!(session.local_reply(aux::MSG_REQ, &[]).is_none());
    }
}
