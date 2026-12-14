//! Untyped BlueZ access for a caller that speaks its own protocol over GATT (obdd: the ELM327 OBD dongle).
use super::{client::Bluez, peer::Endpoint, Error};
use dbus::arg::{AppendAll, PropMap, ReadAll};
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
}
