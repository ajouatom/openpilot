//! Exercise the real BlueZ client on a private bus, without any host Bluetooth devices.
use super::{RadioState, bluez::Bluez};
use std::{
    io::{BufRead, BufReader, ErrorKind},
    process::{Child, Command, Stdio},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    time::Duration,
};
use tokio::{
    sync::Semaphore,
    time::{sleep, timeout},
};
use zbus::{
    Connection, ObjectServer,
    connection::Builder,
    fdo,
    message::Header,
    zvariant::{ObjectPath, OwnedObjectPath},
};

pub(super) const ADDRESS: &str = "12:34:56:78:9A:BC";
const ADAPTER: &str = "/org/bluez/hci0";
const DEVICE: &str = "/org/bluez/hci0/dev_12_34_56_78_9A_BC";

struct Adapter(bool);

#[zbus::interface(name = "org.bluez.Adapter1")]
impl Adapter {
    #[zbus(property)]
    fn powered(&self) -> bool {
        true
    }

    #[zbus(property)]
    fn discovering(&self) -> bool {
        self.0
    }

    fn start_discovery(&mut self) {
        self.0 = true;
    }

    fn stop_discovery(&mut self) {
        self.0 = false;
    }

    async fn remove_device(
        &self,
        path: OwnedObjectPath,
        #[zbus(object_server)] server: &ObjectServer,
    ) -> fdo::Result<()> {
        server.remove::<Device, _>(path).await?;
        Ok(())
    }
}

struct Agents(Option<(String, OwnedObjectPath)>);

async fn registered_agent(conn: &Connection) -> fdo::Result<(String, OwnedObjectPath)> {
    let agents = conn
        .object_server()
        .interface::<_, Agents>("/org/bluez")
        .await?;
    agents
        .get()
        .await
        .0
        .clone()
        .ok_or_else(|| fdo::Error::Failed("missing agent".into()))
}

#[zbus::interface(name = "org.bluez.AgentManager1")]
impl Agents {
    fn register_agent(
        &mut self,
        path: OwnedObjectPath,
        _capability: &str,
        #[zbus(header)] header: Header<'_>,
    ) {
        self.0 = Some((header.sender().unwrap().to_string(), path));
    }

    fn unregister_agent(&mut self, _path: OwnedObjectPath) {
        self.0 = None;
    }
}

#[derive(Default)]
struct Device {
    paired: AtomicBool,
    trusted: bool,
    connected: AtomicBool,
    board: bool,
    service: bool,
    /// Holds Connect like a device that is switched off.
    absent: Option<Arc<Semaphore>>,
}

#[zbus::interface(name = "org.bluez.Device1")]
impl Device {
    #[zbus(property)]
    fn address(&self) -> &str {
        ADDRESS
    }

    #[zbus(property)]
    fn alias(&self) -> &str {
        "Test keyboard"
    }

    #[zbus(property)]
    fn name(&self) -> &str {
        if self.board { "Carrot-B1" } else { "" }
    }

    #[zbus(property, name = "UUIDs")]
    fn uuids(&self) -> Vec<String> {
        if self.service {
            vec!["db340a90-804c-4ead-af37-8a0e6af754a1".into()]
        } else {
            vec![]
        }
    }

    #[zbus(property)]
    fn paired(&self) -> bool {
        self.paired.load(Ordering::Relaxed)
    }

    #[zbus(property)]
    fn trusted(&self) -> bool {
        self.trusted
    }

    #[zbus(property)]
    fn set_trusted(&mut self, trusted: bool) {
        self.trusted = trusted;
    }

    #[zbus(property)]
    fn connected(&self) -> bool {
        self.connected.load(Ordering::Relaxed)
    }

    // Keep the interface readable by GetManagedObjects while confirmation is pending.
    async fn pair(&self, #[zbus(connection)] conn: &Connection) -> fdo::Result<()> {
        let (owner, path) = registered_agent(conn).await?;
        conn.call_method(
            Some(owner.as_str()),
            path,
            Some("org.bluez.Agent1"),
            "RequestConfirmation",
            &(ObjectPath::try_from(DEVICE).unwrap(), 123456_u32),
        )
        .await?;
        self.paired.store(true, Ordering::Relaxed);
        Ok(())
    }

    async fn connect(&self) {
        if let Some(gate) = &self.absent {
            gate.acquire().await.unwrap().forget();
        }
        self.connected
            .store(self.trusted && self.paired(), Ordering::Relaxed);
    }

    fn disconnect(&self) {
        self.connected.store(false, Ordering::Relaxed);
    }
}

pub(super) struct Bus {
    service: Connection,
    _daemon: Daemon,
}

impl Bus {
    pub(super) async fn advertise(&self, board: bool, service: bool) {
        let device = self
            .service
            .object_server()
            .interface::<_, Device>(DEVICE)
            .await
            .unwrap();
        let mut device = device.get_mut().await;
        device.board = board;
        device.service = service;
    }

    /// BlueZ no longer lists the device.
    pub(super) async fn drop_device(&self) {
        let server = self.service.object_server();
        assert!(server.remove::<Device, _>(DEVICE).await.unwrap());
    }

    pub(super) async fn plug_adapter(&self, present: bool) {
        let server = self.service.object_server();
        assert!(if present {
            server.at(ADAPTER, Adapter(false)).await.unwrap()
        } else {
            server.remove::<Adapter, _>(ADAPTER).await.unwrap()
        });
    }
}

struct Daemon(Child);

impl Drop for Daemon {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

pub(super) async fn bus() -> Option<(Bus, String)> {
    let mut daemon = match Command::new("dbus-daemon")
        .args(["--session", "--nofork", "--print-address=1"])
        .stdout(Stdio::piped())
        .spawn()
    {
        Ok(child) => Daemon(child),
        Err(err) if err.kind() == ErrorKind::NotFound => return None,
        Err(err) => panic!("starting private dbus-daemon: {err}"),
    };
    let mut address = String::new();
    BufReader::new(daemon.0.stdout.take().unwrap())
        .read_line(&mut address)
        .unwrap();
    let address = address.trim();
    assert!(address.starts_with("unix:"));
    let service = Builder::address(address)
        .unwrap()
        .name("org.bluez")
        .unwrap()
        .serve_at("/", fdo::ObjectManager)
        .unwrap()
        .serve_at("/org/bluez", Agents(None))
        .unwrap()
        .serve_at(ADAPTER, Adapter(false))
        .unwrap()
        .serve_at(DEVICE, Device::default())
        .unwrap()
        .build()
        .await
        .unwrap();
    Some((
        Bus {
            service,
            _daemon: daemon,
        },
        address.to_owned(),
    ))
}

async fn wait_for(radio: &Bluez, ready: impl Fn(&RadioState) -> bool) -> RadioState {
    loop {
        let state = radio.snapshot().await.unwrap();
        if ready(&state) {
            return state;
        }
        sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test]
async fn bluez_discovery_pairing_and_removal() {
    let Some((bus, address)) = bus().await else {
        return;
    };
    timeout(Duration::from_secs(10), async {
        let radio = Bluez::isolated(address.clone());
        let initial = radio.snapshot().await.unwrap();
        assert!(initial.powered && !initial.discovering);
        assert_eq!(initial.devices.len(), 1);
        let device = &initial.devices[0];
        assert_eq!(device.address, ADDRESS);
        assert_eq!(device.name, "Test keyboard");
        assert!(!device.paired && !device.connected);
        radio.scan().await.unwrap();
        assert!(radio.snapshot().await.unwrap().discovering);

        radio.action(ADDRESS, "pair").await.unwrap();
        let pending = wait_for(&radio, |state| state.prompt.is_some()).await;
        assert_eq!(pending.pairing.as_deref(), Some(ADDRESS));
        let prompt = pending.prompt.unwrap();
        assert_eq!(prompt.kind, "confirm");
        assert_eq!(prompt.value, "123456");

        // Another bus peer cannot dismiss a live prompt, even with the registered path.
        let (owner, path) = registered_agent(&bus.service).await.unwrap();
        let peer = Builder::address(address.as_str()).unwrap().build().await.unwrap();
        let cancel = peer.call_method(Some(owner.as_str()), path, Some("org.bluez.Agent1"), "Cancel", &()).await;
        assert!(matches!(cancel, Err(zbus::Error::MethodError(name, _, _)) if name.as_str() == "org.bluez.Error.Rejected"));
        let other = Bluez::isolated(address);
        assert!(other.snapshot().await.unwrap().prompt.is_none());
        assert!(other.answer(&prompt.id, "yes").await.is_err());
        assert!(radio.answer("stale", "yes").await.is_err());
        assert!(!radio.snapshot().await.unwrap().devices[0].paired);
        radio.answer(&prompt.id, "yes").await.unwrap();
        let paired = wait_for(&radio, |state| state.pairing.is_none() && state.devices[0].connected).await;
        assert!(paired.devices[0].paired && paired.prompt.is_none() && paired.failed.is_none());
        assert!(radio.answer(&prompt.id, "yes").await.is_err());

        radio.action(ADDRESS, "disconnect").await.unwrap();
        assert!(!radio.snapshot().await.unwrap().devices[0].connected);
        radio.action(ADDRESS, "connect").await.unwrap();
        assert!(radio.snapshot().await.unwrap().devices[0].connected);
        radio.action(ADDRESS, "disconnect").await.unwrap();
        radio.action(ADDRESS, "forget").await.unwrap();
        assert!(radio.snapshot().await.unwrap().devices.is_empty());
        radio.close().await;
        wait_for(&other, |state| !state.discovering).await;
        other.close().await;
    })
    .await
    .expect("BlueZ lifecycle timed out");
}

#[tokio::test]
async fn status_stays_available_while_a_device_does_not_answer() {
    let Some((bus, address)) = bus().await else {
        return;
    };
    let gate = Arc::new(Semaphore::new(0));
    let device = bus
        .service
        .object_server()
        .interface::<_, Device>(DEVICE)
        .await
        .unwrap();
    device.get_mut().await.absent = Some(gate.clone());
    timeout(Duration::from_secs(10), async {
        let radio = Arc::new(Bluez::isolated(address));
        let worker = radio.clone();
        let connecting = tokio::spawn(async move { worker.action(ADDRESS, "connect").await });
        sleep(Duration::from_millis(200)).await;
        let state = timeout(Duration::from_secs(1), radio.snapshot()).await;
        assert_eq!(
            state
                .expect("status waited for Connect")
                .unwrap()
                .devices
                .len(),
            1
        );
        assert!(!connecting.is_finished());
        gate.add_permits(1);
        connecting.await.unwrap().unwrap();
    })
    .await
    .unwrap();
}
