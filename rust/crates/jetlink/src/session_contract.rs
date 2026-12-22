//! One immutable graph/wire contract per connected session.
use crate::{contract, model_spec::ModelSpec, parallax, wire::Version, Error};
use serde_json::Value;
#[derive(Clone, Debug)]
pub struct SessionContract {
    pub spec: ModelSpec,
    pub version: Version,
    /// The Jetson package behind a Parallax graph; None for every other graph.
    pub parallax: Option<parallax::Profile>,
    raw: Value,
    packed: usize,
    output: usize,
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
        Self::with_parallax(raw, version, None)
    }
    /// `profile` is what both ends agreed on. It says nothing about another
    /// graph, and a Parallax graph never runs without it or on protocol 3.
    pub fn with_parallax(
        raw: Value,
        version: Version,
        profile: Option<parallax::Profile>,
    ) -> Result<Self, Error> {
        let spec = ModelSpec::parse(&serde_json::to_vec(&raw)?)?;
        // The native contract keeps its historic v2 layout. Approved Orin
        // navigation models use the same local scalar layout as v3.
        let packed = if version == Version::V2 && raw == contract::contract()? {
            contract::PACKED_FLOATS
        } else {
            spec.packed_count(version)?
        };
        let (parallax, packed, output) = if spec.sha256 == parallax::MODEL_SHA {
            let profile = profile
                .filter(|_| version == Version::V2)
                .ok_or(Error::Contract(parallax::MISMATCH))?;
            (Some(profile), packed + profile.floats(), parallax::REPLY)
        } else {
            (None, packed, spec.output_count()?)
        };
        Ok(Self {
            spec,
            version,
            parallax,
            raw,
            packed,
            output,
        })
    }
    pub fn raw(&self) -> &Value {
        &self.raw
    }
    pub fn packed_count(&self) -> usize {
        self.packed
    }
    /// Floats in a reply: the whole graph output, or the Parallax summary.
    pub fn output_count(&self) -> usize {
        self.output
    }
    /// The peer model takes the maneuver command and the route map.
    pub fn navigation(&self) -> bool {
        self.spec.navigation() || self.parallax == Some(parallax::Profile::NooV8)
    }
    pub fn check_input(&self, warped: &[u8], packed: &[f32]) -> Result<(), Error> {
        if warped.len() != contract::WARPED_BYTES
            || packed.len() != self.packed
            || !packed.iter().all(|v| v.is_finite())
        {
            return Err(Error::Contract("session input shape/finite"));
        }
        Ok(())
    }
    pub fn check_output(&self, output: &[f32]) -> Result<(), Error> {
        if output.len() != self.output || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("session output shape/finite"));
        }
        Ok(())
    }
}
