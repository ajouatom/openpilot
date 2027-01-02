use super::{
    identity::{deduplicate, position_valid, Candidate},
    Hyundai,
};
use crate::{
    base::Base,
    point::{Point, Source},
    Error,
};

#[derive(Clone, Copy)]
pub(super) enum Corner {
    Radar235,
    Radar180,
}

struct Layout {
    first: u32,
    messages: u32,
    slots: u32,
    offset: u64,
    source: Source,
}

impl Corner {
    fn layout(self) -> Layout {
        match self {
            Self::Radar235 => Layout {
                first: 0x235,
                messages: 20,
                slots: 1,
                offset: 200,
                source: Source::Corner235,
            },
            Self::Radar180 => Layout {
                first: 0x180,
                messages: 5,
                slots: 2,
                offset: 240,
                source: Source::Corner180,
            },
        }
    }
}

impl Hyundai {
    pub(super) fn update_corner(&mut self, base: &mut Base, corner: Corner) -> Result<(), Error> {
        let layout = corner.layout();
        let (reader, updated) = match corner {
            Corner::Radar235 => (&mut self.rcp_corner_objects, &self.updated_corner_objects),
            Corner::Radar180 => (
                &mut self.rcp_corner_objects_180,
                &self.updated_corner_objects_180,
            ),
        };
        let Some(reader) = reader else {
            return Ok(());
        };
        if updated.is_empty() {
            return self.clear_corner(base, corner);
        }
        let mut candidates = Vec::new();
        for index in 0..layout.messages {
            let address = layout.first + index;
            for slot in 0..layout.slots {
                let prefix = match corner {
                    Corner::Radar235 => "OBJ_".to_owned(),
                    Corner::Radar180 => format!("SLOT{}_", slot + 1),
                };
                let distance = reader.signal(address, &format!("{prefix}REL_POS_X"))?;
                let lateral = reader.signal(address, &format!("{prefix}REL_POS_Y"))?;
                let velocity = reader.signal(address, &format!("{prefix}REL_VEL_X"))?;
                let lateral_velocity = reader.signal(address, &format!("{prefix}REL_VEL_Y"))?;
                let acceleration = reader.signal(address, &format!("{prefix}REL_ACCEL_X"))?;
                let quality = reader.signal(address, &format!("{prefix}QUAL_LEVEL"))?;
                if quality > 0. && position_valid(distance, lateral) && velocity > -99. {
                    candidates.push(Candidate {
                        slot: layout.offset + u64::from(index * layout.slots + slot),
                        object_id: reader.signal(address, &format!("{prefix}OBJECT_ID"))? as i64,
                        age: reader.signal(address, &format!("{prefix}AGE"))? as i64,
                        quality: quality as i64,
                        distance,
                        lateral,
                        velocity,
                        lateral_velocity,
                        acceleration,
                        // Format B has no room for it.
                        heading: match corner {
                            Corner::Radar235 => reader.signal(address, "OBJ_HEADING")?,
                            Corner::Radar180 => 0.,
                        },
                    });
                }
            }
        }
        for slot in layout.offset..layout.offset + u64::from(layout.messages * layout.slots) {
            clear_point(
                base.pts
                    .get_mut(&slot)
                    .ok_or(Error::Contract("Hyundai corner point absent"))?,
                base.v_ego,
            );
        }
        let candidates = deduplicate(&candidates);
        let ids = self
            .corner_object_track_ids
            .assign(layout.source, &candidates)?;
        for candidate in candidates {
            let point = base
                .pts
                .get_mut(&candidate.slot)
                .ok_or(Error::Contract("Hyundai corner point absent"))?;
            point.measured = true;
            point.track_id = ids[&candidate.slot];
            point.radar_source = layout.source;
            point.d_rel = candidate.distance as f32;
            point.y_rel = candidate.lateral as f32;
            point.v_rel = candidate.velocity as f32;
            point.v_lead = (candidate.velocity + base.v_ego) as f32;
            point.a_rel = candidate.acceleration as f32;
            point.yv_rel = candidate.lateral_velocity as f32;
            point.heading = candidate.heading as f32;
        }
        Ok(())
    }

    pub(super) fn clear_corner(&mut self, base: &mut Base, corner: Corner) -> Result<(), Error> {
        let layout = corner.layout();
        for slot in layout.offset..layout.offset + u64::from(layout.messages * layout.slots) {
            clear_point(
                base.pts
                    .get_mut(&slot)
                    .ok_or(Error::Contract("Hyundai corner point absent"))?,
                base.v_ego,
            );
        }
        self.corner_object_track_ids.clear_source(layout.source);
        Ok(())
    }
}

fn clear_point(point: &mut Point, ego: f64) {
    point.measured = false;
    point.d_rel = 0.;
    point.y_rel = 0.;
    point.v_rel = 0.;
    point.v_lead = ego as f32;
    point.a_rel = f32::NAN;
    point.yv_rel = 0.;
    point.heading = 0.;
}

#[cfg(test)]
mod tests {
    use crate::{
        base::Base,
        databases::Databases,
        decoder::{
            hyundai::{Environment, Hyundai},
            Config,
        },
        settings::Settings,
        Error,
    };
    use openpilot_can::{Frame, Packet};
    use openpilot_cereal::{car_capnp::radar_data::radar_point::RadarSource, log_capnp::event};

    struct Corners;
    impl Settings for Corners {
        fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
            Ok(i32::from(key == "EnableCornerRadar"))
        }
    }

    #[test]
    fn the_heading_of_real_objects_is_published() {
        let dbc = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../../opendbc_repo/opendbc/dbc"
        );
        let mut base = Base::new(0., 0.05).unwrap();
        let mut radar = Hyundai::new(
            &Config {
                candidate: "HYUNDAI_IONIQ_5_PE".into(),
                brand: None,
                delay: 0.,
                period: 0.05,
                unavailable: false,
                flags: 1 << 13,
                ext_flags: 1 << 12,
                safety_count: 1,
            },
            &mut base,
            Some("hyundai_canfd_generated"),
            &mut Environment {
                databases: &mut Databases::new(dbc.into()),
                clock: &mut || 0,
                emit: &mut |_: &str| (),
                settings: &mut Corners,
            },
        )
        .unwrap();
        // From the car: one that turns left with us, one that comes towards us, an empty slot.
        let frames = [
            (
                0x235,
                0x4971_7028_ffde_227b_8280_098a_3e22_ea6f_u128,
                0x0915_a3b1_3e38_ab22_u64,
            ),
            (
                0x238,
                0x7cef_3123_49b2_1380_48c1_3712_39f3_61af,
                0xfcdc_2206_3839_e726,
            ),
            (
                0x248,
                0xb73b_a000_0000_0000_80f3_0300_e803_08f4,
                0xf13f_3a01_1894_3100,
            ),
        ]
        .map(|(address, object, rest)| Frame {
            address,
            data: [&object.to_be_bytes()[..], &rest.to_be_bytes(), &[0; 8]].concat(),
            bus: 1,
        });
        // Published on every fifth batch here.
        let data = (1..=5)
            .filter_map(|i| {
                let packet = Packet {
                    mono_time: i * 10_000_000,
                    frames: frames.to_vec(),
                };
                radar.update(&mut base, &[packet]).unwrap()
            })
            .last()
            .unwrap();
        let bytes = crate::wire::encode(&data, true, 1).unwrap();
        let message = capnp::serialize::read_message(&bytes[..], Default::default()).unwrap();
        let event::LiveTracks(tracks) = message
            .get_root::<event::Reader<'_>>()
            .unwrap()
            .which()
            .unwrap()
        else {
            panic!("liveTracks expected")
        };
        let points = tracks.unwrap().get_points().unwrap();
        let seen: Vec<_> = points
            .iter()
            .filter(|point| point.get_radar_source() == Ok(RadarSource::Corner235))
            .map(|point| [point.get_d_rel(), point.get_y_rel(), point.get_heading()])
            .collect();
        let expected = [[6.5, 1.9, 0.41], [16.4, 11.15, -3.02]];
        assert_eq!(seen.len(), expected.len(), "{seen:?}");
        for (value, expected) in seen.as_flattened().iter().zip(expected.as_flattened()) {
            assert!((value - expected).abs() < 1e-4, "{seen:?}");
        }
    }
}
