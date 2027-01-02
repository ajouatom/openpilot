//! Source driving graph contracts; protocol version and model generation are independent.
use crate::{wire::Version, Error};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub const LEGACY_JSON: &str = include_str!("../data/cinque_v2.json");
/// `navigation` floats a navigation graph takes after the 12 scalars.
pub const NAVIGATION_FLOATS: usize = 47;
/// `nav_map` bytes (uint8 256x256) sent after the packed floats when a frame
/// carries a new map (wire flag NAV_MAP).
pub const NAV_MAP_BYTES: usize = 256 * 256;
/// What comma's modeld gives an extra input when the server names no value:
/// 1.0 in every behavior-conditioned model so far.
const EXTRA_INPUT_VALUES: [(&str, f32); 1] = [("behavior_cond", 1.0)];
/// An extra input is conditioning, a few floats a frame; a bigger one needs
/// code that knows what it is.
const MAX_EXTRA_FLOATS: usize = 64;

/// Camera layout and WorldView tail negotiated by the session's model spec.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WorldViewMode {
    #[default]
    None,
    UnifiedV1,
    DualWideV2,
    NativeRgbV3 {
        height: usize,
        width: usize,
    },
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
pub struct ModelSpec {
    pub sha256: String,
    pub nbytes: u64,
    #[serde(default = "default_frame_skip")]
    pub frame_skip: usize,
    pub checkpoint: Option<String>,
    pub input_shapes: BTreeMap<String, Vec<usize>>,
    pub output_shapes: BTreeMap<String, Vec<usize>>,
    pub output_slices: BTreeMap<String, Vec<Option<i64>>>,
    /// The inputs beyond the camera, the scalars, navigation and the graph's
    /// own state that the server stages from the last packed floats, in name
    /// order (`behavior_cond`). A server from before them names none, and a
    /// graph with such an input is refused then.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub extra_inputs: Vec<String>,
    /// What comma's modeld gives each, as the App's model index publishes it.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub extra_input_values: BTreeMap<String, f32>,
}
fn default_frame_skip() -> usize {
    4
}
fn count(shape: &[usize]) -> Result<usize, Error> {
    if shape.is_empty() || shape.contains(&0) {
        return Err(Error::Contract("model shape"));
    }
    shape.iter().try_fold(1usize, |total, &n| {
        total
            .checked_mul(n)
            .filter(|&v| v <= 32 << 20)
            .ok_or(Error::Contract("model shape size"))
    })
}
impl ModelSpec {
    pub fn parse(bytes: &[u8]) -> Result<Self, Error> {
        if bytes.len() > 65536 {
            return Err(Error::Contract("model spec size"));
        }
        let value: Self = serde_json::from_slice(bytes)?;
        value.validate()?;
        Ok(value)
    }
    /// Legacy new_img discriminator. Use uses_state_loop for recurrent staging.
    pub fn stateful(&self) -> bool {
        self.input_shapes.contains_key("new_img")
    }
    /// A navigation (NOO) graph such as carrot's N16: a 256x256 route map
    /// and the 47-float maneuver input beside the camera.
    pub fn navigation(&self) -> bool {
        self.input_shapes.contains_key("nav_map") || self.input_shapes.contains_key("navigation")
    }
    /// Both the new_img and native RGB graphs maintain their own recurrent state.
    pub fn uses_state_loop(&self) -> bool {
        self.stateful() || matches!(self.worldview_mode(), WorldViewMode::NativeRgbV3 { .. })
    }

    pub fn worldview(&self) -> bool {
        self.worldview_mode() != WorldViewMode::None
    }

    pub fn warped_bytes(&self) -> usize {
        match self.worldview_mode() {
            WorldViewMode::DualWideV2 => crate::contract::WARPED_BYTES + 3 * 384 * 512 + 4,
            WorldViewMode::NativeRgbV3 { height, width } => 6 * height * width,
            _ => crate::contract::WARPED_BYTES,
        }
    }

    fn extended_camera(&self) -> bool {
        [
            "roi_img",
            "roi_valid",
            "state_roi_hist",
            "road_img",
            "wide_img",
        ]
        .iter()
        .any(|k| self.input_shapes.contains_key(*k))
    }

    pub fn worldview_mode(&self) -> WorldViewMode {
        use WorldViewMode::*;
        let input = |name: &str| self.input_shapes.get(name).map(Vec::as_slice);
        let output = |name: &str| self.output_shapes.get(name).map(Vec::as_slice);
        if self.navigation()
            || !crate::worldview_u1::INPUT_SHAPES
                .iter()
                .all(|(k, shape)| input(k) == Some(*shape))
            || !crate::worldview_u1::OUTPUT_WIDTHS
                .iter()
                .all(|(name, width)| self.has(name, *width))
            || !self.has("noo_aux", crate::worldview_u1::NOO_AUX_WIDTH)
        {
            return None;
        }
        // Never downgrade a partial extension to the old 393216-byte contract.
        if !self.extended_camera() {
            return if self.stateful() { UnifiedV1 } else { None };
        }
        if !self.extra_inputs.is_empty()
            || output("outputs") != Some(&[1, 20257])
            || input("traffic_convention") != Some(&[1, 2])
            || input("action_t") != Some(&[1, 2])
        {
            return None;
        }
        let mode = if self.stateful() {
            if input("new_img") != Some(&[2, 6, 128, 256])
                || input("desire").is_none_or(|shape| count(shape).ok() != Some(8))
                || input("roi_img") != Some(&[1, 3, 384, 512])
                || input("roi_valid") != Some(&[1, 6])
                || input("state_roi_hist") != Some(&[1, 5, 32, 64])
                || output("next_state_roi_hist") != input("state_roi_hist")
            {
                return None;
            }
            DualWideV2
        } else {
            let Some(&[1, 3, height, width]) = input("road_img") else {
                return None;
            };
            if input("wide_img") != input("road_img")
                || input("desire") != Some(&[8])
                || !(256..=640).contains(&height)
                || !height.is_multiple_of(2)
                || width != 2 * height
            {
                return None;
            }
            NativeRgbV3 { height, width }
        };
        if self.valid_state_pairs(mode) {
            mode
        } else {
            None
        }
    }

    fn valid_state_pairs(&self, mode: WorldViewMode) -> bool {
        let mut pairs = 0;
        for name in self.input_shapes.keys() {
            let camera = match mode {
                WorldViewMode::NativeRgbV3 { .. } => {
                    matches!(name.as_str(), "road_img" | "wide_img")
                }
                WorldViewMode::DualWideV2 => {
                    matches!(name.as_str(), "new_img" | "roi_img" | "roi_valid")
                }
                _ => name == "new_img",
            };
            if camera
                || matches!(
                    name.as_str(),
                    "desire" | "traffic_convention" | "action_t" | "nav_map" | "navigation"
                )
                || (mode != WorldViewMode::None && crate::worldview_u1::is_worldview_input(name))
                || self.extra_inputs.contains(name)
            {
                continue;
            }
            if !name.starts_with("state_") {
                return false;
            }
            pairs += 1;
        }
        // Match in the reverse direction so checking a live session does not
        // allocate a temporary next_state_* string for each state tensor.
        pairs > 0
            && self.output_shapes.len() == pairs + 1
            && self.output_shapes.iter().all(|(name, shape)| {
                name == "outputs"
                    || name.strip_prefix("next_").is_some_and(|state| {
                        state.starts_with("state_") && self.input_shapes.get(state) == Some(shape)
                    })
            })
    }
    /// The graph also returns the camera features Parallax reads.
    pub fn parallax(&self) -> bool {
        // The original Springbock exposes these same features without a
        // named slice. Only accept that exception for the exact stock file.
        self.has("parallax_vision", crate::noo_v8::VISION)
            || (self.sha256 == "74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9"
                && self.output_count().ok() == Some(22040)
                && self.range("hidden_state").ok() == Some([2066, 18450]))
    }
    /// carrot's Springbock NOO v8: the graph returns its turn pass's plan
    /// too, and `noo_v8` puts it into the ordinary outputs.
    pub fn noo_v8(&self) -> bool {
        self.navigation()
            && self.parallax()
            && self.has("noo_steer", 1)
            && ((self.has("noo_plan", openpilot_parallax::noo::PLAN_FLOATS)
                && self.has("noo_action", 4))
                || (self.has("noo_lateral", 166) && self.has("noo_curb", 33)))
    }
    fn has(&self, name: &str, width: usize) -> bool {
        self.range(name)
            .is_ok_and(|[start, stop]| stop - start == width)
    }
    /// The floats of the extra inputs, which end every packed frame: the same
    /// every frame, so the values are known before the first one or the model
    /// is refused. Never zeros for want of a value: the outputs change with
    /// them (`behavior_cond` 0 and 1 drive differently).
    pub fn extra_floats(&self) -> Result<Vec<f32>, Error> {
        let mut floats = Vec::new();
        for name in self.extra_inputs.iter().collect::<BTreeSet<_>>() {
            let shape = self
                .input_shapes
                .get(name)
                .ok_or(Error::Contract("extra model input missing"))?;
            let size = count(shape)?;
            if size > MAX_EXTRA_FLOATS {
                return Err(Error::Contract("extra model input size"));
            }
            let value = self
                .extra_input_values
                .get(name)
                .copied()
                .or_else(|| {
                    EXTRA_INPUT_VALUES
                        .iter()
                        .find(|(known, _)| known == name)
                        .map(|&(_, value)| value)
                })
                .filter(|value| value.is_finite())
                .ok_or(Error::Contract("extra model input has no known value"))?;
            floats.resize(floats.len() + size, value);
        }
        Ok(floats)
    }
    pub fn output_count(&self) -> Result<usize, Error> {
        count(
            self.output_shapes
                .get("outputs")
                .ok_or(Error::Contract("model output missing"))?,
        )
    }
    pub fn range(&self, name: &str) -> Result<[usize; 2], Error> {
        let section = self
            .output_slices
            .get(name)
            .ok_or(Error::Contract("model slice missing"))?;
        if !(1..=3).contains(&section.len())
            || section.get(2).copied().flatten().is_some_and(|v| v != 1)
        {
            return Err(Error::Contract("model slice step"));
        }
        let total = self.output_count()? as i64;
        let normalize = |value: Option<i64>, default| -> Result<usize, Error> {
            let value = value.unwrap_or(default);
            if !(-total..=total).contains(&value) {
                return Err(Error::Contract("model slice bounds"));
            }
            Ok(if value < 0 { total + value } else { value } as usize)
        };
        let (start, stop) = if section.len() == 1 {
            (None, section[0])
        } else {
            (section[0], section[1])
        };
        let result = [normalize(start, 0)?, normalize(stop, total)?];
        if result[0] >= result[1] {
            return Err(Error::Contract("model slice empty"));
        }
        Ok(result)
    }
    pub fn packed_count(&self, version: Version) -> Result<usize, Error> {
        if version == Version::V2
            && self.uses_state_loop()
            && (self.extended_camera() || !crate::jetson_pick::supports_v2(self))
        {
            return Err(Error::Contract("stateful graph requires protocol 3"));
        }
        let extra = self.extra_floats()?.len();
        if extra > 0 && version == Version::V2 {
            return Err(Error::Contract("extra model inputs require protocol 3"));
        }
        if version == Version::V3 || self.uses_state_loop() {
            return Ok(12
                + extra
                + if self.navigation() {
                    NAVIGATION_FLOATS
                } else {
                    0
                });
        }
        let shape = self
            .input_shapes
            .get("features_buffer")
            .ok_or(Error::Contract("features missing"))?;
        count(shape.get(2..).ok_or(Error::Contract("features shape"))?)
            .and_then(|v| v.checked_add(12).ok_or(Error::Contract("packed size")))
    }
    pub fn validate(&self) -> Result<(), Error> {
        if self.sha256.len() != 64
            || !self
                .sha256
                .bytes()
                .all(|v| v.is_ascii_digit() || (b'a'..=b'f').contains(&v))
            || !(1..=4 << 30).contains(&self.nbytes)
            || self.frame_skip != 4
        {
            return Err(Error::Contract("model identity/context"));
        }
        for shape in self
            .input_shapes
            .values()
            .chain(self.output_shapes.values())
        {
            count(shape)?;
        }
        let shape = |name: &str, expected: &[usize]| {
            self.input_shapes.get(name).is_some_and(|v| v == expected)
        };
        if !shape("traffic_convention", &[1, 2]) || !shape("action_t", &[1, 2]) {
            return Err(Error::Contract("model scalar inputs"));
        }
        self.extra_floats()?;
        let extra = |name: &str| self.extra_inputs.iter().any(|v| v == name);
        if [
            "new_img",
            "road_img",
            "wide_img",
            "roi_img",
            "roi_valid",
            "state_roi_hist",
            "desire",
            "img",
            "big_img",
            "desire_pulse",
            "features_buffer",
            "traffic_convention",
            "action_t",
            "nav_map",
            "navigation",
            "wv_lane",
            "wv_agent",
            "wv_element",
            "wv_route",
            "wv_ego",
            "wv_mask",
        ]
        .into_iter()
        .any(extra)
            || self
                .extra_inputs
                .iter()
                .any(|name| self.output_shapes.contains_key(&format!("next_{name}")))
        {
            return Err(Error::Contract("extra model input names"));
        }
        let mode = self.worldview_mode();
        let native = matches!(mode, WorldViewMode::NativeRgbV3 { .. });
        if self.extended_camera() && mode == WorldViewMode::None {
            return Err(Error::Contract("invalid extended camera contract"));
        }
        if self.stateful() || native {
            if (!native && !shape("new_img", &[2, 6, 128, 256]))
                || self
                    .input_shapes
                    .get("desire")
                    .map_or(Ok(0), |v| count(v))?
                    != 8
            {
                return Err(Error::Contract("stateful camera/desire"));
            }
            if self.navigation()
                && (!shape("nav_map", &[1, 1, 256, 256]) || !shape("navigation", &[1, 47]))
            {
                return Err(Error::Contract("navigation inputs"));
            }
            let has_any_wv_input = self
                .input_shapes
                .keys()
                .any(|k| crate::worldview_u1::is_worldview_input(k));
            let has_any_wv_output = self
                .output_slices
                .keys()
                .any(|k| crate::worldview_u1::is_worldview_output(k));
            if (has_any_wv_input || has_any_wv_output) && mode == WorldViewMode::None {
                return Err(Error::Contract(
                    "incomplete or invalid WorldView-LS2 contract",
                ));
            }
            if !self.valid_state_pairs(mode) {
                return Err(Error::Contract("graph state contract"));
            }
        } else {
            if self
                .input_shapes
                .keys()
                .any(|k| crate::worldview_u1::is_worldview_input(k))
                || self
                    .output_slices
                    .keys()
                    .any(|k| crate::worldview_u1::is_worldview_output(k))
            {
                return Err(Error::Contract("WorldView-LS2 requires stateful graph"));
            }
            let names = self
                .input_shapes
                .keys()
                .map(String::as_str)
                .filter(|name| !extra(name))
                .collect::<BTreeSet<_>>();
            if names
                != BTreeSet::from([
                    "img",
                    "big_img",
                    "desire_pulse",
                    "features_buffer",
                    "traffic_convention",
                    "action_t",
                ])
                || self.output_shapes.len() != 1
                || !shape("img", &[1, 12, 128, 256])
                || !shape("big_img", &[1, 12, 128, 256])
            {
                return Err(Error::Contract("queued model inputs"));
            }
            let desire = &self.input_shapes["desire_pulse"];
            let features = &self.input_shapes["features_buffer"];
            if desire.len() != 3
                || desire[0] != 1
                || desire[2] != 8
                || features.len() < 3
                || features[0] != 1
            {
                return Err(Error::Contract("recurrent inputs"));
            }
            let hidden = self.range("hidden_state")?;
            if hidden[1] - hidden[0] != count(&features[2..])? {
                return Err(Error::Contract("hidden state size"));
            }
        }
        let outputs = self
            .output_shapes
            .get("outputs")
            .ok_or(Error::Contract("outputs missing"))?;
        if outputs.len() != 2 || outputs[0] != 1 || self.output_count()? > 65536 {
            return Err(Error::Contract("driving output shape"));
        }
        if self.output_slices.contains_key("parallax_vision")
            && (!self.parallax()
                || self.range("parallax_vision")? != [18452, 22040]
                || self.range("hidden_state")? != [2066, 18450])
        {
            return Err(Error::Contract("invalid Parallax camera features"));
        }
        if [
            "noo_steer",
            "noo_curb",
            "noo_lateral",
            "noo_plan",
            "noo_action",
        ]
        .iter()
        .any(|name| self.output_slices.contains_key(*name))
            && !self.noo_v8()
        {
            return Err(Error::Contract("incomplete NOO v8 output set"));
        }
        let mut ranges = self
            .output_slices
            .keys()
            .map(|k| self.range(k))
            .collect::<Result<Vec<_>, _>>()?;
        ranges.sort();
        if ranges.windows(2).any(|v| v[0][1] > v[1][0]) {
            return Err(Error::Contract("overlapping model slices"));
        }
        for (name, widths) in [
            ("lane_lines", &[528][..]),
            ("lane_lines_prob", &[8]),
            ("road_edges", &[264]),
            ("meta", &[55]),
            ("desire_pred", &[32]),
            ("pose", &[12]),
            ("wide_from_device_euler", &[6]),
            ("road_transform", &[12]),
            ("plan", &[990, 4955]),
            ("lead", &[144, 102]),
            ("lead_prob", &[3]),
            ("desire_state", &[8]),
        ] {
            let range = self.range(name)?;
            if !widths.contains(&(range[1] - range[0])) {
                return Err(Error::Contract("driving output semantics"));
            }
        }
        if self.output_slices.contains_key("action") {
            let r = self.range("action")?;
            if ![2, 4].contains(&(r[1] - r[0])) {
                return Err(Error::Contract("action output"));
            }
        }
        let legacy: Self = serde_json::from_str(LEGACY_JSON)?;
        if self.sha256 == legacy.sha256 {
            let mut canonical = self.clone();
            for section in canonical.output_slices.values_mut() {
                if section.len() == 1 {
                    section.insert(0, None);
                }
                section.truncate(2);
            }
            if canonical != legacy {
                return Err(Error::Contract("legacy model identity mismatch"));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod navigation_tests {
    use super::*;

    #[test]
    fn v8_addons_need_the_whole_layout_and_matching_camera_rows() {
        let mut spec = ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        spec.output_shapes.insert("outputs".into(), vec![1, 22240]);
        spec.output_slices.remove("map_features");
        spec.output_slices.remove("navigation_features");
        for (name, start, end) in [
            ("pad", 18450, 18452),
            ("parallax_vision", 18452, 22040),
            ("noo_lateral", 22040, 22206),
            ("noo_steer", 22206, 22207),
            ("noo_curb", 22207, 22240),
        ] {
            spec.output_slices
                .insert(name.into(), vec![Some(start), Some(end)]);
        }
        spec.validate().unwrap();
        let mut noo = crate::noo_v8::NooV8::for_spec(&spec).unwrap().unwrap();
        assert!(noo.apply(&mut [0.; 64], &Default::default()).is_err());
        for name in ["noo_lateral", "noo_steer", "noo_curb", "parallax_vision"] {
            let mut partial = spec.clone();
            partial.output_slices.remove(name);
            assert!(partial.validate().is_err());
        }
        spec.output_slices
            .insert("hidden_state".into(), vec![Some(2066), Some(18449)]);
        assert!(spec.validate().is_err());
    }

    #[test]
    fn carrot_n16_is_a_valid_navigation_graph_with_59_packed_floats() {
        let spec = ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        assert!(spec.stateful() && spec.navigation());
        assert_eq!(
            spec.packed_count(Version::V3).unwrap(),
            12 + NAVIGATION_FLOATS
        );
        // Half a navigation contract, or the wrong map shape, is refused.
        let mut half = spec.clone();
        half.input_shapes.remove("nav_map");
        assert!(half.validate().is_err());
        let mut wrong = spec.clone();
        wrong
            .input_shapes
            .insert("nav_map".into(), vec![1, 1, 128, 128]);
        assert!(wrong.validate().is_err());
        let legacy = ModelSpec::parse(LEGACY_JSON.as_bytes()).unwrap();
        assert!(!legacy.navigation());
    }
}

#[cfg(test)]
mod extra_input_tests {
    use super::*;

    /// comma's Behavior Conditioning Model (openpilot cb734f8b1) as the App
    /// sends its spec.
    const CONDITIONED: &[u8] = include_bytes!("../data/behavior_conditioning.json");

    #[test]
    fn the_conditioned_model_takes_its_value_as_the_last_packed_float() {
        let spec = ModelSpec::parse(CONDITIONED).unwrap();
        assert_eq!(spec.extra_floats().unwrap(), [1.]);
        assert_eq!(spec.packed_count(Version::V3).unwrap(), 13);
        assert!(spec.packed_count(Version::V2).is_err());
        // The App's value is used, the built-in one only without it.
        let mut other = spec.clone();
        other.extra_input_values = BTreeMap::from([("behavior_cond".into(), 0.5)]);
        assert_eq!(other.extra_floats().unwrap(), [0.5]);
        other.extra_input_values.clear();
        assert_eq!(other.extra_floats().unwrap(), [1.]);
        assert!(other.validate().is_ok());
    }

    #[test]
    fn an_extra_input_nobody_can_fill_is_refused() {
        let spec = ModelSpec::parse(CONDITIONED).unwrap();
        // A server from before extra inputs does not name it.
        let mut unnamed = spec.clone();
        unnamed.extra_inputs.clear();
        assert!(unnamed.validate().is_err());
        let mut nan = spec.clone();
        nan.extra_input_values
            .insert("behavior_cond".into(), f32::NAN);
        assert!(nan.validate().is_err());
        let mut big = spec.clone();
        big.input_shapes.insert("behavior_cond".into(), vec![1, 65]);
        assert!(big.validate().is_err());
        let mut unknown = spec.clone();
        unknown.input_shapes.insert("mood".into(), vec![1, 1]);
        unknown.extra_inputs.push("mood".into());
        assert!(unknown.validate().is_err());
        unknown.extra_input_values.insert("mood".into(), 0.25);
        assert_eq!(unknown.extra_floats().unwrap(), [1., 0.25]);
        assert!(unknown.validate().is_ok());
        // Neither the graph's state nor an input of ours can pass as one.
        for name in ["state_feat_q", "desire", "traffic_convention"] {
            let mut wrong = spec.clone();
            wrong.extra_inputs.push(name.into());
            wrong.extra_input_values.insert(name.into(), 1.);
            assert!(wrong.validate().is_err(), "{name}");
        }
    }

    #[test]
    fn every_other_spec_is_written_as_before() {
        let spec = ModelSpec::parse(include_bytes!("../data/n16.json")).unwrap();
        let text = serde_json::to_string(&spec).unwrap();
        assert!(!text.contains("extra_input"));
        let mut named: serde_json::Value = serde_json::from_str(&text).unwrap();
        named["extra_inputs"] = serde_json::json!([]);
        assert_eq!(
            ModelSpec::parse(&serde_json::to_vec(&named).unwrap()).unwrap(),
            spec
        );
    }
}
