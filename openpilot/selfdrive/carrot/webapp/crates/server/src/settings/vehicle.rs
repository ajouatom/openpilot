use carrot_protocol::ErrorCode;
use std::{collections::BTreeMap, sync::LazyLock};

// Only exact document names recognized by opendbc.car.selected_car are selectable.
// SupportedCars* may also contain dashcam-only models.
type Models = BTreeMap<String, (String, String)>;

pub(crate) fn models() -> Result<&'static Models, ErrorCode> {
    static MODELS: LazyLock<Result<Models, serde_json::Error>> = LazyLock::new(|| {
        serde_json::from_str(include_str!("../../../../web/catalog/vehicles.json"))
    });
    MODELS.as_ref().map_err(|_| ErrorCode::Unavailable)
}
