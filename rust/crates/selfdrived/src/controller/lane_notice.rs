//! Tells the driver why the lane change he asked for with the lever goes nowhere. drivingd
//! finds it out (`desire`: `DENIED`, `TOLD`) and says it in modelV2.meta.desireLog. Like
//! `steering_notice` this uses the unused selfdriveState alert slot: no event, no sound.
use super::{views::Views, Error};
use openpilot_cereal::log_capnp::{
    model_data_v2::meta_data,
    selfdrive_state::{self, AlertSize},
};
use openpilot_messaging::state::State;
use openpilot_ui_framework::multilang::Multilang;

/// The driver's lane change waits where none can go: "lane" (none there) or "line" (its line
/// is not to be crossed), and whether he is to be told now.
pub(super) fn denied(meta: meta_data::Reader<'_>) -> Result<Option<(&str, bool)>, Error> {
    let log = meta.get_desire_log()?.to_str()?;
    Ok(log.split_once("DENIED=").map(|(_, why)| {
        why.strip_suffix(",TOLD")
            .map_or((why, false), |why| (why, true))
    }))
}

pub(super) fn publish(
    output: &mut selfdrive_state::Builder<'_>,
    state: &State,
    language: &Multilang,
) -> Result<(), Error> {
    let shown = output.reborrow().into_reader();
    let topic = state.topic("modelV2")?;
    if !shown.get_alert_type()?.is_empty() || !topic.valid || !topic.alive {
        return Ok(());
    }
    let text = match denied(Views { state }.model()?.get_meta()?)? {
        Some(("lane", true)) => "No lane on that side",
        Some(("line", true)) => "This line is not to be crossed",
        _ => return Ok(()),
    };
    output.set_alert_type("laneChangeDenied/warning");
    output.set_alert_text1(language.tr(text));
    output.set_alert_size(AlertSize::Small);
    Ok(())
}
