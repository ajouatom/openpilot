use crate::{
    lead::Lead,
    radar::{Radar, RadarPoint, RadarSource},
    Error,
};
use openpilot_cereal::{car_capnp::radar_data, log_capnp::radar_state};

pub fn lead(value: radar_state::lead_data::Reader<'_>) -> Lead {
    Lead {
        d_rel: f64::from(value.get_d_rel()),
        y_rel: f64::from(value.get_y_rel()),
        v_rel: f64::from(value.get_v_rel()),
        a_rel: f64::from(value.get_a_rel()),
        v_lead: f64::from(value.get_v_lead()),
        d_path: f64::from(value.get_d_path()),
        v_lat: f64::from(value.get_v_lat()),
        v_lead_k: f64::from(value.get_v_lead_k()),
        a_lead_k: f64::from(value.get_a_lead_k()),
        fcw: value.get_fcw(),
        status: value.get_status(),
        a_lead_tau: f64::from(value.get_a_lead_tau()),
        model_prob: f64::from(value.get_model_prob()),
        radar: value.get_radar(),
        radar_track_id: value.get_radar_track_id(),
        a_lead: f64::from(value.get_a_lead()),
        j_lead: f64::from(value.get_j_lead()),
        score: f64::from(value.get_score()),
        cut_out_time: f64::from(value.get_cut_out_time()),
        cut_out_confidence: f64::from(value.get_cut_out_confidence()),
    }
}

pub fn radar(value: radar_state::Reader<'_>) -> Result<Radar, Error> {
    Ok(Radar {
        lead_one: lead(value.get_lead_one()?),
        lead_two: lead(value.get_lead_two()?),
        lead_cut_in_risk: lead(value.get_lead_cut_in_risk()?),
        lead_left: lead(value.get_lead_left()?),
        lead_right: lead(value.get_lead_right()?),
    })
}

fn point(value: radar_data::radar_point::Reader<'_>) -> RadarPoint {
    RadarPoint {
        track_id: value.get_track_id(),
        measured: value.get_measured(),
        d_rel: f64::from(value.get_d_rel()),
        v_rel: f64::from(value.get_v_rel()),
        a_rel: f64::from(value.get_a_rel()),
        a_lead: f64::from(value.get_a_lead()),
        j_lead: f64::from(value.get_j_lead()),
        radar_source: RadarSource(match value.get_radar_source() {
            Ok(source) => source.into(),
            Err(capnp::NotInSchema(raw)) => raw,
        }),
    }
}

pub fn points(value: radar_data::Reader<'_>) -> Result<Vec<RadarPoint>, Error> {
    Ok(value.get_points()?.iter().map(point).collect())
}

pub(crate) fn selected_points(
    value: radar_data::Reader<'_>,
    radar: &Radar,
) -> Result<[Option<RadarPoint>; 2], Error> {
    let tracks = value.get_points()?;
    let selected = crate::fast_radar::select_points(radar, tracks.iter(), |p| p.get_track_id());
    Ok(selected.map(|item| item.map(point)))
}

pub(crate) fn healthy(errors: radar_data::error::Reader<'_>) -> bool {
    !errors.get_can_error()
        && !errors.get_radar_fault()
        && !errors.get_wrong_config()
        && !errors.get_radar_unavailable_temporary()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cars_ahead_beside_us_keep_their_sides() -> Result<(), Error> {
        let mut message = capnp::message::Builder::new_default();
        let mut state = message.init_root::<radar_state::Builder>();
        state.reborrow().init_lead_left().set_d_rel(30.);
        state.reborrow().init_lead_right().set_d_rel(40.);
        let radar = radar(state.into_reader())?;
        assert_eq!((radar.lead_left.d_rel, radar.lead_right.d_rel), (30., 40.));
        Ok(())
    }

    #[test]
    fn decoding_only_selected_tracks_still_rejects_duplicate_ids() {
        let mut radar = Radar::default();
        radar.lead_one.radar_track_id = 10;
        radar.lead_two.radar_track_id = 11;
        let mut message = capnp::message::Builder::new_default();
        let mut data = message.init_root::<radar_data::Builder>();
        data.reborrow().init_errors().set_radar_fault(true);
        let mut tracks = data.init_points(5);
        for (i, id) in [10, 11, 42, 10, 10].into_iter().enumerate() {
            let mut point = tracks.reborrow().get(i as u32);
            point.set_track_id(id);
            point.set_measured(true);
            point.set_d_rel(20. + i as f32);
        }
        let reader = message.get_root_as_reader::<radar_data::Reader>().unwrap();
        assert!(!healthy(reader.get_errors().unwrap()));
        let [first, second] = selected_points(reader, &radar).unwrap();
        assert!(first.is_none());
        let lead = second.unwrap();
        assert_eq!((lead.track_id, lead.measured, lead.d_rel), (11, true, 21.));
        radar.lead_one.radar_track_id = 11;
        let both = selected_points(reader, &radar).unwrap();
        assert!(both.iter().all(|p| p.is_some_and(|p| p.track_id == 11)));
    }
}
