use crate::camera::Image;
use crate::usb_model::{Controls, UsbModel};
use crate::Error;
use openpilot_model_runtime::{
    catalog::{Bundle, Kind},
    qcom::{QcomBundle, QcomModel},
    CpuModel,
};
use openpilot_modeld::{
    inputs::PolicyInputs, navigation::NAVIGATION_LEN, parse::RawOutputs,
    prediction::DrivingPrediction,
};
use openpilot_msgq::VisionMetadata;

mod t6w5;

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
    t6w5: Option<t6w5::Navigation>,
    usb: Option<UsbModel>,
    internal_dirty: bool,
    jetlink_prepared: bool,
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
        if t6w5::has_navigation_contract(bundle) {
            return Err(Error::Contract("T6w5 is reserved for Jetson USB"));
        }
        // SAFETY: the caller guarantees trusted immutable executable kernels.
        unsafe { Self::load_internal(bundle, priority, None) }
    }

    /// Load the pinned T6w5 native bundle for offline validation using its approved graph digest.
    ///
    /// # Safety
    /// The caller must authorize T6w5 selection and supply the approved graph
    /// digest for this bundle's trusted QCOM kernels.
    pub unsafe fn load_t6w5(
        bundle: &'a Bundle,
        priority: u8,
        graph_sha256: &str,
    ) -> Result<Self, Error> {
        t6w5::validate(bundle)?;
        // SAFETY: the approved graph digest binds the trusted executable kernels.
        unsafe { Self::load_internal(bundle, priority, Some(graph_sha256)) }
    }

    unsafe fn load_internal(
        bundle: &'a Bundle,
        priority: u8,
        t6w5_graph_sha256: Option<&str>,
    ) -> Result<Self, Error> {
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
        // (524 values); Cheddar and Scarab take twelve, North Dakota those and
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
            || (t6w5_graph_sha256.is_none() && is_recurrent(bundle) && packed > 13 * 4)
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
        let backend = match (bundle.backend.as_str(), t6w5_graph_sha256) {
            ("qcom-cl", Some(graph_sha256)) => {
                let native = QcomBundle::load_verified(&bundle.directory, graph_sha256)?;
                t6w5::validate_qcom_graph(&native)?;
                // SAFETY: the caller guarantees the QCOM kernel memory contract.
                Backend::Qcom(unsafe { QcomModel::from_bundle(native, priority) }?)
            }
            // SAFETY: the caller guarantees trusted immutable executable kernels.
            ("cpu-clang" | "cpu-llvm", None) => {
                Backend::Cpu(unsafe { CpuModel::load(&bundle.directory) }?)
            }
            ("qcom-cl", None) if openpilot_model_runtime::catalog::is_scarab(bundle) => {
                let native = openpilot_model_runtime::catalog::scarab_qcom(bundle)?;
                // SAFETY: the pinned graph binds the trusted executable kernels.
                Backend::Qcom(unsafe { QcomModel::from_bundle(native, priority) }?)
            }
            // SAFETY: the caller guarantees the QCOM kernel memory contract.
            ("qcom-cl", None) => {
                Backend::Qcom(unsafe { QcomModel::load(&bundle.directory, priority) }?)
            }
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
            t6w5: t6w5_graph_sha256.map(|_| t6w5::Navigation::new()),
            usb: None,
            internal_dirty: false,
            jetlink_prepared: false,
        })
    }

    /// The running model's id, as InternalDrivingModelStatus reports it.
    pub fn model_id(&self) -> &'static str {
        if self.t6w5.is_some() {
            t6w5::ID
        } else {
            crate::internal_model::identify(self.bundle).id
        }
    }

    pub fn reset_internal(&mut self) -> Result<(), Error> {
        self.jetlink_prepared = false;
        match &mut self.backend {
            Backend::Cpu(model) => model.reset_mutable()?,
            Backend::Qcom(model) => model.reset_mutable()?,
        }
        self.inputs = PolicyInputs::new(self.hidden[1] - self.hidden[0])?;
        self.input_bytes.fill(0);
        self.output_bytes.fill(0);
        self.output_values.fill(0.);
        if let Some(navigation) = &mut self.t6w5 {
            navigation.map_needs_upload = true;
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

    /// Exercise actual warp, policy and readback, then discard synthetic history.
    pub fn warm_internal(&mut self, image: &Image) -> Result<(), Error> {
        if self.uses_usb() {
            return Err(Error::Contract("warm standby before selecting eGPU"));
        }
        let identity = [1., 0., 0., 0., 1., 0., 0., 0., 1.];
        self.inputs.update(0, false, 0., 0.);
        let result = (|| {
            for _ in 0..3 {
                if self.infer(image, image, [identity; 2], false)?.is_none() {
                    return Err(Error::Contract("internal standby warmup omitted output"));
                }
            }
            Ok(())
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

    /// Whether native inference takes T6w5 navigation inputs.
    pub fn internal_navigation_model(&self) -> bool {
        self.t6w5.is_some()
    }

    /// Stage the current frame's navigation and any changed mapsd image.
    /// `None` reuses the last image. Pass an all-zero image when the map expires.
    pub fn set_t6w5_navigation(
        &mut self,
        navigation: &[f32; NAVIGATION_LEN],
        mode: i64,
        changed_map: Option<&[u8]>,
    ) -> Result<(), Error> {
        self.t6w5
            .as_mut()
            .ok_or(Error::Contract(
                "T6w5 navigation requires its native runtime",
            ))?
            .update(navigation, mode, changed_map)
    }

    pub fn infer(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
        prepare_only: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        self.jetlink_prepared = false;
        if let Some(usb) = &mut self.usb {
            return usb.infer_with_prepare([main.bytes(), extra.bytes()], transforms, prepare_only);
        }
        self.bind_internal_images(main, extra, transforms)?;
        self.pack_internal_inputs()?;
        self.internal_dirty = true;
        self.backend.execute("prepare")?;
        self.run_internal_policy(prepare_only, false)
    }

    fn bind_internal_images(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
    ) -> Result<(), Error> {
        self.backend.frame("frame", main)?;
        self.backend.frame("big_frame", extra)?;
        for (name, matrix) in ["tfm", "big_tfm"].into_iter().zip(transforms) {
            let mut bytes = [0; 36];
            for (target, value) in bytes.chunks_exact_mut(4).zip(matrix) {
                target.copy_from_slice(&value.to_ne_bytes());
            }
            self.backend.write(name, &bytes)?;
        }
        Ok(())
    }

    fn pack_internal_inputs(&mut self) -> Result<(), Error> {
        if let Some(navigation) = &mut self.t6w5 {
            navigation.pack(&self.inputs, &mut self.input_bytes);
            if navigation.map_needs_upload {
                self.backend.write("nav_map", &navigation.map_bytes)?;
                navigation.map_needs_upload = false;
            }
        } else {
            let recurrent = self.inputs.recurrent();
            let packed = if self.recurrent {
                &recurrent[..]
            } else {
                self.inputs.packed()
            };
            for (target, value) in self.input_bytes.chunks_exact_mut(4).zip(packed) {
                target.copy_from_slice(&value.to_ne_bytes());
            }
        }
        self.backend.write("packed_npy_inputs", &self.input_bytes)?;
        Ok(())
    }

    fn run_internal_policy(
        &mut self,
        prepare_only: bool,
        validate_finite: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        // Recurrent models advance their history through a full policy call.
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
        if validate_finite && !self.internal_output_is_finite() {
            return Err(Error::Contract("non-finite internal standby output"));
        }
        if !self.recurrent {
            self.inputs
                .set_features(&self.output_values[self.hidden[0]..self.hidden[1]])?;
        }
        let outputs = RawOutputs::new(
            &self.output_values,
            &self.bundle.descriptor.metadata.output_slices,
        )?;
        let prediction = if self.t6w5.is_some() {
            t6w5::parse_prediction(&outputs)?
        } else {
            DrivingPrediction::parse(&outputs)?
        };
        Ok(Some(prediction))
    }

    pub fn supports_jetlink_standby(&self) -> bool {
        // The CD210 source pinned by models/driving_supercombo.onnx.
        const CD210_SHA: &str = "f73a9e535523d5e9acb9e642c64e33d631825dc8ba74123757d107cedd047bb5";
        matches!(self.backend, Backend::Qcom(_))
            && self.model_id() == crate::internal_model::CD210.id
            && self
                .bundle
                .descriptor
                .sources
                .get("onnx")
                .map(String::as_str)
                == Some(CD210_SHA)
    }

    /// CD210 shares the current warp with the peer. Invalidate only the four
    /// history inputs, after the peer request has left the frame thread.
    /// A full device reset here would reload weights and erase the warp.
    pub fn restart_prepared_standby(&mut self, controls: Controls) -> Result<(), Error> {
        if !self.jetlink_prepared || self.uses_usb() || !self.supports_jetlink_standby() {
            return Err(Error::Contract("no CD210 standby warp"));
        }
        static ZERO: [u8; 5 * 6 * 128 * 256] = [0; 5 * 6 * 128 * 256];
        // The backend verifies each input's byte count before writing it.
        for (name, len) in [
            ("img_q", ZERO.len()),
            ("big_img_q", ZERO.len()),
            ("feat_q", 96 * 512 * 4),
            ("desire_q", 100 * 8 * 4),
        ] {
            self.backend.write(name, &ZERO[..len])?;
        }
        self.inputs = PolicyInputs::new(self.hidden[1] - self.hidden[0])?;
        self.update_inputs(controls);
        Ok(())
    }

    /// Run CD210 policy for the current frame immediately after a successful
    /// `warp_for_jetlink`. Its input, image queue and feedback updates match
    /// `infer`, while the graph consumes the already-computed warp.
    pub fn infer_prepared_jetlink(
        &mut self,
        prepare_only: bool,
        validate_finite: bool,
    ) -> Result<Option<DrivingPrediction>, Error> {
        if !std::mem::take(&mut self.jetlink_prepared) || self.uses_usb() {
            return Err(Error::Contract("missing current Jetlink prepare"));
        }
        self.pack_internal_inputs()?;
        self.run_internal_policy(prepare_only, validate_finite)
    }

    pub fn internal_output_is_finite(&self) -> bool {
        self.output_values.iter().all(|value| value.is_finite())
    }

    pub fn warp_for_jetlink(
        &mut self,
        main: &Image,
        extra: &Image,
        transforms: [[f32; 9]; 2],
    ) -> Result<Vec<u8>, Error> {
        self.jetlink_prepared = false;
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
        if warped.bytes()? != openpilot_jetlink::contract::WARPED_BYTES {
            return Err(Error::Contract("Jetlink warped shape"));
        }
        self.bind_internal_images(main, extra, transforms)?;
        self.internal_dirty = true;
        self.backend.execute("prepare")?;
        let mut bytes = vec![0; openpilot_jetlink::contract::WARPED_BYTES];
        self.backend.read("warped", &mut bytes)?;
        self.jetlink_prepared = true;
        Ok(bytes)
    }

    pub fn raw_predictions(&self) -> &[u8] {
        self.usb
            .as_ref()
            .map_or(&self.output_bytes, |usb| usb.client.raw_output())
    }
    pub fn update_inputs(&mut self, controls: Controls) {
        match &mut self.usb {
            Some(usb) => usb.update(controls),
            None => controls.apply(&mut self.inputs),
        }
    }
    pub fn enable_usb(&mut self, model: UsbModel) {
        self.jetlink_prepared = false;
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
