//! A KeyboardDisplay agent for one outbound Pair. Only the BlueZ owner
//! pinned by this operation can ask about the selected object.
use super::{Failure, PairPrompt};
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::{Mutex, oneshot};
use tokio::time::timeout;
use zbus::message::Header;
use zbus::zvariant::ObjectPath;

#[cfg(test)]
mod tests;

#[derive(Debug, zbus::DBusError)]
#[zbus(prefix = "org.bluez.Error")]
enum Error {
    Rejected,
    Canceled,
}

#[derive(Default)]
struct Pending {
    closed: bool,
    prompt: Option<PairPrompt>,
    reply: Option<oneshot::Sender<String>>,
}

impl Pending {
    fn show(&mut self, kind: &str, value: String) -> Result<String, Error> {
        if self.closed || self.reply.is_some() {
            return Err(Error::Rejected);
        }
        let mut nonce = [0; 16];
        getrandom::fill(&mut nonce).map_err(|_| Error::Canceled)?;
        let id = format!("{:032x}", u128::from_le_bytes(nonce));
        self.prompt = Some(PairPrompt {
            id: id.clone(),
            kind: kind.into(),
            value,
        });
        Ok(id)
    }

    fn answer(&mut self, id: &str, value: &str) -> Result<(), Failure> {
        let prompt = self
            .prompt
            .as_ref()
            .filter(|p| p.id == id)
            .ok_or(Failure::Conflict)?;
        let valid = match prompt.kind.as_str() {
            "confirm" | "service" => value == "yes",
            "pin" => (1..=16).contains(&value.len()) && !value.chars().any(char::is_control),
            "passkey" => {
                (1..=6).contains(&value.len()) && value.bytes().all(|b| b.is_ascii_digit())
            }
            _ => return Err(Failure::Conflict),
        };
        if !valid {
            return Err(Failure::Invalid);
        }
        let tx = self.reply.take().ok_or(Failure::Conflict)?;
        self.prompt = None;
        tx.send(value.to_owned()).map_err(|_| Failure::Conflict)
    }
}

#[derive(Clone)]
pub(super) struct Agent {
    owner: String,
    target: String,
    pending: Arc<Mutex<Pending>>,
}

impl Agent {
    pub(super) fn new(owner: &str, target: &str) -> Self {
        Self {
            owner: owner.into(),
            target: target.into(),
            pending: Arc::default(),
        }
    }

    pub(super) async fn prompt(&self) -> Option<PairPrompt> {
        self.pending.lock().await.prompt.clone()
    }

    pub(super) async fn answer(&self, id: &str, value: &str) -> Result<(), Failure> {
        self.pending.lock().await.answer(id, value)
    }

    pub(super) async fn close(&self) {
        let mut pending = self.pending.lock().await;
        pending.closed = true;
        pending.prompt = None;
        pending.reply = None;
    }

    fn verify(&self, header: &Header<'_>, device: Option<&ObjectPath<'_>>) -> Result<(), Error> {
        if header.sender().map(|s| s.as_str()) != Some(self.owner.as_str())
            || header.interface().map(|s| s.as_str()) != Some("org.bluez.Agent1")
            || device.is_some_and(|path| path.as_str() != self.target)
        {
            return Err(Error::Rejected);
        }
        Ok(())
    }

    async fn ask(
        &self,
        header: Header<'_>,
        device: ObjectPath<'_>,
        kind: &str,
        value: String,
    ) -> Result<String, Error> {
        self.verify(&header, Some(&device))?;
        let (tx, rx) = oneshot::channel();
        let id = {
            let mut pending = self.pending.lock().await;
            let id = pending.show(kind, value)?;
            pending.reply = Some(tx);
            id
        };
        match timeout(Duration::from_secs(60), rx).await {
            Ok(Ok(answer)) => Ok(answer),
            _ => {
                // A cancellation may already have been followed by another request.
                let mut pending = self.pending.lock().await;
                if pending
                    .prompt
                    .as_ref()
                    .is_some_and(|prompt| prompt.id == id)
                {
                    pending.prompt = None;
                    pending.reply = None;
                }
                Err(Error::Canceled)
            }
        }
    }

    async fn display(
        &self,
        header: Header<'_>,
        device: ObjectPath<'_>,
        value: String,
    ) -> Result<(), Error> {
        self.verify(&header, Some(&device))?;
        self.pending.lock().await.show("display", value)?;
        Ok(())
    }
}

// Keep all methods on &self so BlueZ can cancel an outstanding request.
#[zbus::interface(name = "org.bluez.Agent1")]
impl Agent {
    async fn request_pin_code(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
    ) -> Result<String, Error> {
        self.ask(header, device, "pin", String::new()).await
    }

    async fn request_passkey(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
    ) -> Result<u32, Error> {
        self.ask(header, device, "passkey", String::new())
            .await?
            .parse()
            .map_err(|_| Error::Rejected)
    }

    async fn request_confirmation(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
        passkey: u32,
    ) -> Result<(), Error> {
        self.ask(header, device, "confirm", format!("{passkey:06}"))
            .await?;
        Ok(())
    }

    async fn request_authorization(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
    ) -> Result<(), Error> {
        self.ask(header, device, "confirm", String::new()).await?;
        Ok(())
    }

    async fn authorize_service(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
        uuid: &str,
    ) -> Result<(), Error> {
        self.ask(header, device, "service", uuid.into()).await?;
        Ok(())
    }

    async fn display_pin_code(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
        pincode: &str,
    ) -> Result<(), Error> {
        self.display(header, device, pincode.to_owned()).await
    }

    async fn display_passkey(
        &self,
        #[zbus(header)] header: Header<'_>,
        device: ObjectPath<'_>,
        passkey: u32,
        _entered: u16,
    ) -> Result<(), Error> {
        self.display(header, device, format!("{passkey:06}")).await
    }

    async fn cancel(&self, #[zbus(header)] header: Header<'_>) -> Result<(), Error> {
        self.verify(&header, None)?;
        let mut pending = self.pending.lock().await;
        pending.prompt = None;
        pending.reply = None;
        Ok(())
    }

    async fn release(&self, #[zbus(header)] header: Header<'_>) -> Result<(), Error> {
        self.verify(&header, None)?;
        self.close().await;
        Ok(())
    }
}
