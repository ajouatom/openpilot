//! One immutable graph/wire contract per connected session.
use crate::{contract, model_spec::ModelSpec, wire::Version, Error};
use serde_json::Value;
#[derive(Clone, Debug)]
pub struct SessionContract {
    pub spec: ModelSpec,
    pub version: Version,
    /// Negotiated Jetson-hosted Parallax/NOO v8 wire mode on v2.
    pub host_parallax: Option<crate::parallax_wire::Mode>,
    raw: Value,
    packed: usize,
    warped: usize,
}
impl SessionContract {
    pub fn native_default() -> &'static Self {
        static NATIVE: std::sync::LazyLock<SessionContract> = std::sync::LazyLock::new(|| {
            SessionContract::native_legacy().expect("embedded native contract validated")
        });
        &NATIVE
    }
    pub fn native_legacy() -> Result<Self, Error> {
        Self::parse(contract::contract()?, Version::V2)
    }
    pub fn parse(raw: Value, version: Version) -> Result<Self, Error> {
        Self::parse_with_parallax(raw, version, None)
    }
    pub fn parse_with_parallax(
        raw: Value,
        version: Version,
        host_parallax: Option<crate::parallax_wire::Mode>,
    ) -> Result<Self, Error> {
        let spec = ModelSpec::parse(&serde_json::to_vec(&raw)?)?;
        let packed = if let Some(mode) = host_parallax {
            if version != Version::V2 {
                return Err(Error::Contract("Jetson Parallax wire requires protocol 2"));
            }
            crate::parallax_wire::validate_spec(&spec)?;
            mode.ipc_packed_floats()
        } else if version == Version::V2 && raw == contract::contract()? {
            // The native contract keeps its historic v2 layout. Approved Orin
            // navigation models use the same local scalar layout as v3.
            contract::PACKED_FLOATS
        } else {
            spec.packed_count(version)?
        };
        Ok(Self {
            warped: spec.warped_bytes(),
            spec,
            version,
            host_parallax,
            raw,
            packed,
        })
    }
    pub fn raw(&self) -> &Value {
        &self.raw
    }
    pub fn warped_bytes(&self) -> usize {
        self.warped
    }
    pub fn packed_count(&self) -> usize {
        self.packed
    }
    pub fn output_count(&self) -> Result<usize, Error> {
        if self.host_parallax.is_some() {
            Ok(crate::parallax_wire::REPLY)
        } else {
            self.spec.output_count()
        }
    }
    /// The floats of a frame with nothing to say, for the warm-up: zeros, but
    /// the extra inputs as every frame on the road has them.
    pub fn resting_packed(&self) -> Result<Vec<f32>, Error> {
        let extra = self.spec.extra_floats()?;
        let mut packed = vec![0.; self.packed.saturating_sub(extra.len())];
        packed.extend_from_slice(&extra);
        Ok(packed)
    }
    pub fn check_input(&self, warped: &[u8], packed: &[f32]) -> Result<(), Error> {
        if warped.len() != self.warped_bytes()
            || packed.len() != self.packed
            || !packed.iter().all(|v| v.is_finite())
        {
            return Err(Error::Contract("session input shape/finite"));
        }
        Ok(())
    }
    pub fn check_output(&self, output: &[f32]) -> Result<(), Error> {
        if output.len() != self.output_count()? || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("session output shape/finite"));
        }
        Ok(())
    }
}
