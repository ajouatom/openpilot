use super::*;
use crate::{
    context::{Actions, PrimeStatus, Translations},
    device::{Config as DeviceConfig, Device},
    onroad::hud::can_badge,
    params::store::Store,
    services,
    state::{ModelStatus, UiState},
};
use openpilot_ui_framework::{
    application::ApplicationConfig, multilang::Multilang, network::WifiSession,
};
use std::{cell::RefCell, path::Path, sync::Arc};
impl Runtime {
    pub fn native(root: &Path) -> Result<Self, crate::Error> {
        let device_type = openpilot_hardware_info::for_runtime()
            .get_device_type()
            .map_err(|error| Error::Io(std::io::Error::other(error)))?;
        let mut platform = scheduling::Native { root: "/".into() };
        scheduling::bootstrap(&mut platform, device_type != "pc")?;
        let config = ApplicationConfig::for_runtime(root, "UI")?;
        let graphics = config.graphics;
        let language = config.language.clone();
        let raw = openpilot_params::Params::for_runtime()?;
        // Chosen before raylib opens its window: both use one display descriptor.
        let road = openpilot_startup_ui::onroad::load(root, &device_type, &language, &raw);
        let app = Application::new(config)?;
        let params = Rc::new(Store::new(raw));
        let memory = Rc::new(Store::new(openpilot_params::Params::for_runtime_at(
            Path::new("/dev/shm/params"),
        )?));
        let persist_root = PathBuf::from(
            openpilot_hardware_info::paths::Paths::default()
                .persist_root()
                .map_err(|error| Error::Io(std::io::Error::other(error)))?,
        );
        let paths = openpilot_usbgpu::model::Paths::for_runtime(
            root,
            openpilot_usbgpu::model::assets(root),
        )
        .map_err(|error| crate::Error::Io(std::io::Error::other(error)))?;
        let models = Arc::new(paths.clone());
        let model_status = Rc::new(move || {
            use openpilot_jetlink::status as badges;
            let now = openpilot_startup_ui::diagnostics::monotonic_now();
            let link = badges::read_fresh(Path::new(badges::LINK_STATUS), now);
            let model = badges::read_fresh(Path::new(badges::MODEL_STATUS), now);
            let saved = badges::read_json(Path::new(badges::LINK_STATUS));
            let recovery = badges::read_recovery(Path::new(badges::RECOVERY_STATUS), now);
            let delivery = badges::read_delivery(&models.cache);
            let detail = |value: &serde_json::Value| {
                let text = value["detail"].as_str().filter(|text| !text.is_empty());
                text.map(str::to_owned)
            };
            openpilot_usbgpu::model::status(&models)
                .map(|status| ModelStatus {
                    compiled: status.compiled,
                    compile_pending: status.compile_pending,
                    delivery_badge: badges::delivery_badge(&delivery).map(Into::into),
                    recovery_badge: badges::recovery_badge(&recovery, &model).map(Into::into),
                    egpu_detail: detail(&recovery)
                        .or_else(|| (delivery["state"] == "error").then(|| detail(&delivery))?),
                    jetlink_badge: badges::badge(&saved, &link, &model, now).map(Into::into),
                    can_link: can_badge::connected(
                        &badges::read_json(Path::new(can_badge::PATH)),
                        now,
                    ),
                })
                .map_err(|error| crate::Error::Io(std::io::Error::other(error)))
        });
        let now = Rc::new(openpilot_startup_ui::diagnostics::monotonic_now);
        let prime =
            services::prime::initial(params.as_ref(), std::env::var("PRIME_TYPE").ok().as_deref())?;
        let context = Context {
            ui: Rc::new(RefCell::new(UiState::new(
                params.as_ref(),
                now(),
                model_status()?,
            )?)),
            messages: Rc::new(RefCell::new(
                openpilot_messaging::runtime::SubMaster::for_runtime(
                    &messages::SERVICES,
                    Default::default(),
                )
                .map_err(|error| Error::Io(std::io::Error::other(error)))?,
            )),
            device: Rc::new(RefCell::new(Device::new(DeviceConfig {
                big: graphics.large_viewport,
                pc: graphics.pc,
                mici: device_type == "mici",
                target_fps: 20,
            }))),
            params,
            memory,
            translations: Translations::new(
                Multilang::new(
                    &root.join("openpilot/selfdrive/ui/translations"),
                    Some(&language),
                )
                .map_err(|error| Error::Io(std::io::Error::other(error)))?,
            ),
            prime: Arc::new(PrimeStatus::new(prime)),
            api: services::Api::new(
                std::env::var("API_HOST").unwrap_or_else(|_| "https://api.commadotai.com".into()),
                root.into(),
                persist_root.clone(),
            ),
            poll_gate: Arc::default(),
            actions: Actions::default(),
            big: graphics.large_viewport,
            pc: graphics.pc,
            device_type: device_type.clone(),
            now_monotonic: now,
            model_status,
            now_wall: Rc::new(chrono::Local::now),
            source_root: root.into(),
            persist_root,
            callbacks: Rc::default(),
        };
        context.sync_services();
        let launcher = std::env::current_exe()?.with_file_name("openpilot-process-child");
        let manager = openpilot_wifi::WifiManager::start(openpilot_wifi::Config {
            launcher: launcher.clone(),
            ..Default::default()
        })
        .map_err(|error| Error::Io(std::io::Error::other(error)))?;
        let resources = Resources {
            network: crate::settings::resources::Network {
                session: WifiSession::new(manager)?,
                params: Rc::new(context.params.raw.as_ref().clone()),
            },
            ticks: app.ticks.clone(),
            egpu: Arc::new(services::egpu::native::Native {
                options: openpilot_usbgpu::check::Options::for_runtime()
                    .map_err(|error| Error::Io(std::io::Error::other(error)))?,
                models: paths,
            }),
        };
        let hardware = Box::new(hardware::Native::new(&device_type, launcher)?);
        let mut runtime = Self::new(
            app,
            context,
            resources,
            hardware,
            "camerad",
            std::env::current_exe()?.with_file_name("openpilot-updated"),
        )?;
        if let Some(road) = road {
            runtime.use_native_road(road)?;
        }
        Ok(runtime)
    }
}
