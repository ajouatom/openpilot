//! The OBD2 dongle pick from server/features/bluetooth.py. obdd connects only to the MAC kept in
//! ObdBleAddress, so the Bluetooth page is where the user chooses the dongle.
use super::{bad, Failure};
use crate::Error;
use openpilot_bluetooth::{bluez::Device, Address};
use openpilot_params::Params;

const KEY: &str = "ObdBleAddress";

pub(super) fn store(params: Option<&Params>) -> Result<&Params, Error> {
    params.ok_or_else(|| Error::Source("Params unavailable".into()))
}

/// The MAC a pick param holds, in upper case; empty when nothing is picked.
pub(super) fn picked(params: Option<&Params>, key: &str) -> String {
    let value = params
        .and_then(|params| params.get(key).ok().flatten())
        .unwrap_or_default();
    String::from_utf8_lossy(&value).trim().to_uppercase()
}

pub(super) fn dongle(params: Option<&Params>) -> String {
    picked(params, KEY)
}

/// Any scanned device: ELM327 clones advertise many names, so the user decides. BLE GATT needs no
/// pairing.
pub(super) fn select(
    params: Option<&Params>,
    mac: &Address,
    devices: &[Device],
) -> Result<(), Failure> {
    if !devices
        .iter()
        .any(|device| device.address.as_deref() == Some(mac.as_str()))
    {
        return Err(bad("Scan for the OBD dongle first"));
    }
    store(params)?
        .put(KEY, mac.as_str().as_bytes())
        .map_err(Error::from)?;
    Ok(())
}

pub(super) fn forget(params: Option<&Params>) -> Result<(), Error> {
    clear(params, KEY)
}

pub(super) fn clear(params: Option<&Params>, key: &str) -> Result<(), Error> {
    match store(params)?.remove(key) {
        // Nothing was picked: Params::remove reports the missing file, Python's remove does not.
        Err(openpilot_params::Error::Io(error)) if error.kind() == std::io::ErrorKind::NotFound => {
            Ok(())
        }
        result => Ok(result?),
    }
}

/// Deleting a device's saved connection drops the OBD2 pick too, when the pick is that device.
pub(super) fn forget_device(params: Option<&Params>, mac: &Address) -> Result<(), Error> {
    if dongle(params) == mac.as_str() {
        forget(params)?;
    }
    Ok(())
}

// test_obd_dongle_pick_is_a_scanned_device_saved_by_address (carrot/bluetooth/tests/test_api.py). No BlueZ
// runs here, so the scan list is handed to the pick directly and the HTTP side goes as far as it can.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{bluetooth_http::Service, Value};
    use hyper::{Request, StatusCode};

    const MAC: &str = "AA:BB:CC:DD:EE:FF";
    const OTHER: &str = "00:11:22:33:44:55";

    fn mac(text: &str) -> Address {
        Address::parse(text).unwrap()
    }

    #[test]
    fn pick_is_a_scanned_device_saved_by_address() {
        let root = tempfile::tempdir().unwrap();
        let store = Params::for_runtime_at(root.path()).unwrap();
        let params = Some(&store);
        // An unpaired BLE dongle: no pairing is needed to pick it.
        let scanned = [Device {
            address: Some(MAC.into()),
            name: "OBDII".into(),
            paired: false,
            connected: false,
            trusted: false,
            uuids: Vec::new(),
            rssi: None,
            battery: None,
        }];

        let unknown = select(params, &mac(OTHER), &scanned); // not scanned
        assert!(matches!(
            unknown,
            Err(Failure::Http(StatusCode::BAD_REQUEST, text)) if text == "Scan for the OBD dongle first"
        ));
        assert_eq!(dongle(params), "");

        select(params, &mac(&MAC.to_lowercase()), &scanned).unwrap();
        // The file obdd reads holds the upper-case MAC.
        assert_eq!(
            std::fs::read(store.directory().join(KEY)).unwrap(),
            MAC.as_bytes()
        );
        assert_eq!(dongle(params), MAC);
        forget(params).unwrap();
        assert_eq!(dongle(params), "");
        forget(params).unwrap(); // nothing picked: still fine

        // Delete (forget) is the Wi-Fi style reset: the OBD2 pick goes with that device, and only with it.
        select(params, &mac(MAC), &scanned).unwrap();
        forget_device(params, &mac(OTHER)).unwrap();
        assert_eq!(dongle(params), MAC);
        forget_device(params, &mac(MAC)).unwrap();
        assert_eq!(dongle(params), "");
        forget_device(params, &mac(MAC)).unwrap(); // deleting a device that is not the pick
    }

    #[test]
    fn without_a_params_store_nothing_is_picked_and_delete_still_works() {
        assert_eq!(dongle(None), "");
        forget_device(None, &mac(MAC)).unwrap();
        assert!(forget(None).is_err());
    }

    #[tokio::test]
    async fn requests_are_guarded_and_status_reports_the_pick() {
        let root = tempfile::tempdir().unwrap();
        let store = Params::for_runtime_at(&root.path().join("params")).unwrap();
        let runtime = root.path().join("runtime");
        std::fs::create_dir(&runtime).unwrap();
        // No BlueZ answers at this bus address, and `true` stands in for sudo.
        let service = Service {
            params: Some(store.clone()),
            ..Service::fields(
                root.path().join("config.json"),
                runtime.clone(),
                "true".into(),
                Some("unix:path=/nonexistent".into()),
                Some(100.),
            )
        };
        let request = Request::builder()
            .header("content-type", "application/json")
            .body(())
            .unwrap();
        let post = |operation: &'static str, body: &str| {
            service.mutate(&request, operation, Value::parse(body).unwrap())
        };
        let picked = format!(r#"{{"address": "{MAC}"}}"#);

        // Driving: every setup request passes on to BlueZ or the files, none is refused for the car's state.
        std::fs::write(
            runtime.join("status.json"),
            r#"{"time": 99.5, "stationary": false}"#,
        )
        .unwrap();
        let config = service.config.clone();
        let remote = r#"{"devices": {"AA:BB:CC:DD:EE:FF": {"profile": "generic", "enabled": true, "mapping": {}}}}"#;
        std::fs::write(&config, remote).unwrap();
        for on in [true, false] {
            let learn = format!(r#"{{"address": "{MAC}", "enabled": {on}}}"#);
            post("learn", &learn).await.unwrap();
            let session = std::fs::read_to_string(runtime.join("learn.json")).unwrap();
            assert_eq!(session.contains(MAC), on);
        }
        post("radio", r#"{"enabled": true}"#).await.unwrap();
        for operation in [
            "scan",
            "pair",
            "connect",
            "disconnect",
            "forget",
            "car-select",
            "b1-register",
        ] {
            let refused = post(operation, &picked).await;
            assert!(matches!(refused, Err(Failure::Bluez(_))), "{operation}");
        }
        // A bad address: 400.
        assert!(matches!(
            post("obd-select", r#"{"address": "bad"}"#).await,
            Err(Failure::Config(_))
        ));
        // Without a scan list there is nothing to pick from, and nothing is saved.
        assert!(matches!(
            post("obd-select", &picked).await,
            Err(Failure::Bluez(_))
        ));

        let reported = || async {
            let status = crate::bluetooth_http::status::status(&service)
                .await
                .unwrap();
            status.get("obd").get("address").string().unwrap()
        };
        assert_eq!(reported().await, "");
        store.put(KEY, MAC.to_lowercase().as_bytes()).unwrap(); // written by hand on the device
        assert_eq!(reported().await, MAC);
        post("obd-forget", "{}").await.unwrap();
        assert_eq!(reported().await, "");
        post("obd-forget", "{}").await.unwrap(); // nothing picked: still 200
    }
}
