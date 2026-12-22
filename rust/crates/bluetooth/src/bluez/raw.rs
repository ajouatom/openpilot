//! Untyped BlueZ access for a caller with a protocol of its own (obdd: the ELM327 OBD dongle; car_audio: A2DP).
use super::{client::Bluez, peer::Endpoint, wire, Error};
use dbus::{
    arg::{AppendAll, PropMap, ReadAll},
    channel::{MatchingReceiver, Sender},
    message::MatchRule,
    Message,
};
use std::collections::HashMap;

impl Bluez {
    /// Every BlueZ object: its path and its properties by interface.
    pub async fn managed_objects(
        &mut self,
    ) -> Result<Vec<(String, HashMap<String, PropMap>)>, Error> {
        let objects = self.objects_public().await?;
        Ok(objects
            .into_iter()
            .map(|(path, interfaces)| (path.to_string(), interfaces))
            .collect())
    }

    /// One org.bluez method call.
    pub async fn call<A: AppendAll, R: ReadAll>(
        &mut self,
        path: &str,
        interface: &str,
        method: &str,
        seconds: u64,
        args: A,
    ) -> Result<R, Error> {
        let peer = self.ensure().await?;
        let endpoint = Endpoint {
            path,
            interface,
            method,
            seconds,
        };
        peer.call(endpoint, args).await
    }

    /// The bluetoothd of now; another one knows nothing of what was registered.
    pub async fn owner(&mut self) -> Result<String, Error> {
        self.ensure().await?.owner().await
    }

    /// Answers bluetoothd's calls to an object of ours (a MediaEndpoint1) for as long as this connection lives. `answer`
    /// runs on the connection's task; None refuses the call. Only the bluetoothd of now is heard.
    pub async fn serve(
        &mut self,
        path: &'static str,
        mut answer: impl FnMut(&Message) -> Option<Message> + Send + 'static,
    ) -> Result<(), Error> {
        let peer = self.ensure().await?;
        let owner = peer.owner().await?;
        let mut rule = MatchRule::new_method_call();
        rule.path = Some(dbus::Path::new(path).map_err(Error::Request)?);
        peer.connection.start_receive(
            rule,
            Box::new(move |message, connection| {
                let bluez = message.sender().as_deref() == Some(owner.as_str());
                let reply = match bluez.then(|| answer(&message)).flatten() {
                    Some(reply) => Ok(reply),
                    None => wire::error(&message, "org.bluez.Error.Rejected"),
                };
                if !message.get_no_reply() {
                    match reply.map(|reply| connection.send(reply)) {
                        Ok(Ok(_)) => {}
                        Ok(Err(())) => eprintln!("BlueZ endpoint reply: connection closed"),
                        Err(error) => eprintln!("BlueZ endpoint reply: {error}"),
                    }
                }
                true
            }),
        );
        Ok(())
    }
}
