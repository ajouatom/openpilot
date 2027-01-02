use crate::camera::Image;
use crate::navigation::RouteInput;
use crate::usb_model::{Controls, UsbModel};
use crate::Error;
use openpilot_model_runtime::{
    catalog::{Bundle, Kind},
    qcom::QcomModel,
    CpuModel,
};
use openpilot_modeld::{inputs::PolicyInputs, parse::RawOutputs, prediction::DrivingPrediction};
use openpilot_msgq::VisionMetadata;
use std::time::{Duration, Instant};

enum Backend {
    Cpu(CpuModel),
    Qcom(QcomModel),
}

impl Backend {
    /// Bind a camera frame in place on the QCOM GPU; copy it elsewhere.
    fn frame(&mut self, name: &str, image: &Image) -> Result<(), Error> {
        if let Self::Qcom(model) = self {
            // SAFETY: VisionIPC keeps the frame mapped at this address until
            // the camera generation ends, which restarts this process.
            if unsafe { model.bind_input(name, image.address(), image.len()) }.is_ok() {
                return Ok(());
            }
        }
        self.write(name, image.bytes())
    }

    fn write(&mut self, name: &str, bytes: &[u8]) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.write_input(name, bytes)?,
            Self::Qcom(model) => model.write_input(name, bytes)?,
        }
        Ok(())
    }

    fn execute(&mut self, name: &str) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.run_entry(name)?,
            Self::Qcom(model) => model.run_entry(name)?,
        }
        Ok(())
    }

    fn read(&self, name: &str, bytes: &mut [u8]) -> Result<(), Error> {
        match self {
            Self::Cpu(model) => model.read_output(name, bytes)?,
            Self::Qcom(model) => {
                let source = model.read_output(name)?;
                if source.len() != bytes.len() {
                    return Err(Error::Contract("model output size changed"));
                }
                bytes.copy_from_slice(source);
            }
        }
        Ok(())
    }
}

pub struct DrivingRuntime<'a> {
    bundle: &'a Bundle,
    backend: Backend,
    pub inputs: PolicyInputs,
    input_bytes: Vec<u8>,
    output_bytes: Vec<u8>,
    output_values: Vec<f32>,
    hidden: [usize; 2],
    /// Image, desire and feature history kept inside the graph (Cheddar):
    /// every call runs the policy, and features are not fed back from here.
    recurrent: bool,
    /// K-model Nav's map and maneuver inputs; no other internal model has them.
    route: Option<RouteInput>,
    usb: Option<UsbModel>,
    internal_dirty: bool,
}

/// The internal model a bundle runs, for logs and the web status.
pub fn model_name(bundle: &Bundle) -> &'static str {
    crate::internal_model::identify(bundle).name
}

fn is_recurrent(bundle: &Bundle) -> bool {
    bundle
        .descriptor
        .inputs
        .iter()
        .any(|input| input.name == "state_img_q")
}

impl<'a> DrivingRuntime<'a> {
    /// # Safety
    /// The bundle must contain trusted immutable native kernels satisfying the CPU/QCOM load contracts.
    pub unsafe fn load(bundle: &'a Bundle, priority: u8) -> Result<Self, Error> {
        if bundle.descriptor.kind != Kind::Driving {
            return Err(Error::Contract("driving daemon requires a driving bundle"));
        }
        let hidden = *bundle
            .descriptor
            .metadata
            .output_slices
            .get("hidden_state")
            .ok_or(Error::Contract("missing hidden state"))?;
        let count = hidden[1]
            .checked_sub(hidden[0])
            .ok_or(Error::Contract("invalid hidden state"))?;
        let inputs = PolicyInputs::new(count)?;
        // CD210 takes desire, traffic, action times and the fed-back features
        // (524 values); Cheddar only the first twelve, North Dakota those and
        // v_ego (13, PolicyInputs::recurrent).
        let packed = bundle
            .descriptor
            .inputs
            .iter()
            .find(|input| input.name == "packed_npy_inputs")
            .ok_or(Error::Contract("missing packed policy inputs"))?
            .bytes()?;
        if packed % 4 != 0
            || packed < 12 * 4
            || packed > inputs.packed().len() * 4
            || (is_recurrent(bundle) && packed > 13 * 4)
        {
            return Err(Error::Contract("invalid packed policy inputs"));
        }
        let output = bundle
            .descriptor
            .outputs
            .iter()
            .find(|output| output.name == "model")
            .ok_or(Error::Contract("missing model output"))?
            .bytes()?;
        if output % 4 != 0 || hidden[1] > output / 4 {
            return Err(Error::Contract("invalid float32 model output"));
        }
        let route_bytes = |name| {
            let input = bundle.descriptor.inputs.iter().find(|i| i.name == name);
            input.map(|input| input.bytes()).transpose()
        };
        let route = match (route_bytes("nav_map")?, route_bytes("navigation")?) {
            (None, None) => None,
            (Some(openpilot_mapsd::output::MAP_BYTES), Some(188)) => Some(RouteInput::default()),
            _ => return Err(Error::Contract("invalid navigation inputs")),
        };
        let backend = match bundle.backend.as_str() {
            // SAFETY: the caller guarantees trusted immutable executable kernels.
            "cpu-clang" | "cpu-llvm" => Backend::Cpu(unsafe { CpuModel::load(&bundle.directory) }?),
            // SAFETY: the caller guarantees the QCOM kernel memory contract.
            "qcom-cl" => Backend::Qcom(unsafe { QcomModel::load(&bundle.directory, priority) }?),
            _ => return Err(Error::Contract("unsupported driving backend")),
        };
        Ok(Self {
            bundle,
            backend,
            inputs,
            input_bytes: vec![0; packed],
            output_bytes: vec![0; output],
            output_values: vec![0.0; output / 4],
            hidden,
            recurrent: is_recurrent(bundle),
            route,
            usb: None,
            internal_dirty: false,
        })
    }

    /// The running model's id, as InternalDrivingModelStatus reports it.
    pub fn model_id(&self) -> &'static str {
        crate::internal_model::identify(self.bundle).id
    }

    pub fn reset_internal(&mut self) -> Result<(), Error> {
        match &mut self.backend {
            Backend::Cpu(model) => model.reset_mutable()?,
            Backend::Qcom(model) => model.reset_mutable()?,
        }
        self.inputs = PolicyInputs::new(self.hidden[1] - self.hidden[0])?;
        self.input_bytes.fill(0);
        self.output_bytes.fill(0);
        self.output_values.fill(0.);
        if let Some(route) = &mut self.route {
            route.resend();
        }
        self.internal_dirty = false;
        Ok(())
    }

    pub fn reset_internal_after_usb(&mut self) -> Result<(), Error> {
        if self.internal_dirty {
            self.reset_internal()?;
        }
        Ok(())
    }

    /// Exercise actual warp, policy and readback, then discard synthetic
    /// history. Returns the fastest frame: other GPU work only adds time.
    pub fn warm_internal(&mut self, image: &Image, frames: usize) -> Result<Duration, Error> {
        if self.uses_usb() {
            return Err(Error::Contract("warm standby before selecting eGPU"));
        }
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        self.inputs.update(0, false, 0., 0.);
        let result = (|| {
            let mut fastest = Duration::MAX;
            for _ in 0..frames {
                let started = Instant::now();
                if self.infer(image, image, [identity; 2], false)?.is_none() {
                    return Err(Error::Contract("internal standby warmup omitted output"));
                }
                fastest = fastest.min(started.elapsed());
            }
            Ok(fastest)
        })();
        self.reset_internal()?;
        result
    }

    pub fn validate_frame(&self, metadata: &VisionMetadata) -> Result<(), Error> {
        let descriptor = &self.bundle.descriptor;
        if [metadata.width, metadata.height] != descriptor.camera.map(|v| v as usize)
            || metadata.stride != descriptor.nv12.stride
            || metadata.uv_offset != descriptor.nv12.stride * descriptor.nv12.y_height
            || metadata.len != descriptor.nv12.bytes
        {
            return Err(Error::Contract(
                "camera layout does not match driving artifact",
            ));
        }
        Ok(())
    }

    pub fn infer(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
        prepare_only: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        if let Some(usb) = &mut self.usb {
            return usb.infer_with_prepare([main.bytes(), extra.bytes()], transforms, prepare_only);
        }
        self.backend.frame("frame", main)?;
        self.backend.frame("big_frame", extra)?;
        for (name, matrix) in ["tfm", "big_tfm"].into_iter().zip(transforms) {
            let mut bytes = [0; 36];
            for (target, value) in bytes.chunks_exact_mut(4).zip(matrix) {
                target.copy_from_slice(&value.to_ne_bytes());
            }
            self.backend.write(name, &bytes)?;
        }
        let recurrent = self.inputs.recurrent();
        let packed = if self.recurrent {
            &recurrent[..]
        } else {
            self.inputs.packed()
        };
        for (target, value) in self.input_bytes.chunks_exact_mut(4).zip(packed) {
            target.copy_from_slice(&value.to_ne_bytes());
        }
        self.backend.write("packed_npy_inputs", &self.input_bytes)?;
        if let Some(route) = &mut self.route {
            if let Some(map) = route.take_map() {
                self.backend.write("nav_map", map)?;
            }
            let command: Vec<u8> = route.command.iter().flat_map(|v| v.to_ne_bytes()).collect();
            self.backend.write("navigation", &command)?;
        }
        self.internal_dirty = true;
        self.backend.execute("prepare")?;
        // Cheddar advances its whole history inside the graph, so a catch-up
        // call is a complete current-frame policy (carrot's CheddarModelState).
        if prepare_only && !self.recurrent {
            return Ok(None);
        }
        self.backend.execute("policy")?;
        self.backend.read("model", &mut self.output_bytes)?;
        for (value, bytes) in self
            .output_values
            .iter_mut()
            .zip(self.output_bytes.chunks_exact(4))
        {
            *value = f32::from_ne_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
        }
        if !self.recurrent {
            self.inputs
                .set_features(&self.output_values[self.hidden[0]..self.hidden[1]])?;
        }
        let outputs = RawOutputs::new(
            &self.output_values,
            &self.bundle.descriptor.metadata.output_slices,
        )?;
        Ok(Some(DrivingPrediction::parse(&outputs)?))
    }

    pub fn warp_for_jetlink(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
    ) -> Result<Vec<u8>, Error> {
        let mut bytes = vec![0; openpilot_jetlink::contract::WARPED_BYTES];
        self.warp_for_jetlink_into(main, extra, transforms, &mut bytes)?;
        Ok(bytes)
    }

    pub fn warp_for_jetlink_into(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
        bytes: &mut [u8],
    ) -> Result<(), Error> {
        if self.bundle.backend != "qcom-cl"
            || !transforms.as_flattened().iter().all(|v| v.is_finite())
        {
            return Err(Error::Contract(
                "Jetlink requires the verified QCOM warp geometry",
            ));
        }
        let warped = self
            .bundle
            .descriptor
            .outputs
            .iter()
            .find(|output| output.name == "warped")
            .ok_or(Error::Contract("missing compiled warp output"))?;
        if bytes.len() != openpilot_jetlink::contract::WARPED_BYTES
            || bytes.len() != warped.bytes()?
        {
            return Err(Error::Contract("Jetlink warped shape"));
        }
        self.backend.frame("frame", main)?;
        self.backend.frame("big_frame", extra)?;
        for (name, matrix) in ["tfm", "big_tfm"].into_iter().zip(transforms) {
            let mut bytes = [0; 36];
            for (target, value) in bytes.chunks_exact_mut(4).zip(matrix) {
                target.copy_from_slice(&value.to_ne_bytes());
            }
            self.backend.write(name, &bytes)?;
        }
        self.internal_dirty = true;
        self.backend.execute("prepare")?;
        self.backend.read("warped", bytes)
    }

    pub fn raw_predictions(&self) -> &[u8] {
        self.usb
            .as_ref()
            .map_or(&self.output_bytes, |usb| usb.client.raw_output())
    }
    pub fn update_inputs(&mut self, mut controls: Controls) {
        match &mut self.usb {
            Some(usb) => usb.update(controls),
            None => {
                // As comma's K-model modeld: the map carries the route, so turn
                // and keep desires are dropped; lane changes are not.
                if self.route.as_ref().is_some_and(RouteInput::live)
                    && matches!(controls.desire, 1 | 2 | 5 | 6)
                {
                    controls.desire = 0;
                }
                controls.apply(&mut self.inputs);
            }
        }
    }
    /// Whether the internal model takes the route map (K-model Nav).
    pub fn takes_route(&self) -> bool {
        self.route.is_some()
    }
    /// Refresh the internal model's route before `update_inputs`; nothing for
    /// a model without one. `driving`: no external model answers the frames.
    pub fn update_route(&mut self, driving: bool) {
        let driving = driving && self.usb.is_none();
        if let Some(route) = &mut self.route {
            route.update(driving);
        }
    }
    pub fn enable_usb(&mut self, model: UsbModel) {
        self.usb = Some(model);
    }
    pub fn uses_usb(&self) -> bool {
        self.usb.is_some()
    }
    pub fn usb_navigation_model(&mut self) -> Option<&mut UsbModel> {
        self.usb
            .as_mut()
            .filter(|model| model.client.info.layout.contains_key("navigation"))
    }
    pub fn disable_usb(&mut self) {
        if let Some(usb) = self.usb.take() {
            usb.controls.apply(&mut self.inputs);
        }
    }
}
