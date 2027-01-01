//! `NaviLimitDisplay`: the colours of AUTO and of the set speed on a classic-CAN cluster
//! follow the limit of the stock navigation (carrot 17106c5a2, 959242876, c3fcadc58).
use super::parser_inputs::{Channel, Inputs};

/// carrot `_cluster_road_limit`. A cached SCC11 does not mean the car still shows AUTO.
pub fn road_limit(inputs: &Inputs, limit: f64) -> f64 {
    let now = inputs.pt.last_update;
    let fresh = |channel, name, address, max_age| {
        let stamp = inputs.stamp(channel, name);
        stamp > 0
            && now >= stamp
            && now - stamp <= max_age
            && inputs
                .parser(channel)
                .is_ok_and(|parser| parser.raw.get(&address).is_some_and(|raw| raw.len() == 8))
    };
    if fresh(Channel::Pt, "Navi_HU", 0x544, 1_999_999_999)
        && fresh(Channel::Cam, "SCC11", 0x420, 200_000_000)
        && limit > 0.
        && limit < 255.
    {
        limit.trunc()
    } else {
        0.
    }
}

pub struct Display {
    pub enabled: bool,
    /// CAN is valid and the cruise main is on.
    pub valid: bool,
    /// SCC11 Navi_SCC_Camera_Act as the radar sends it.
    pub camera_act: Option<f64>,
    pub metric: bool,
    pub limit: f64,
    /// The speed the driver set; `shown` goes down to the limit at a camera.
    pub driver_set: f64,
    pub shown: f64,
    pub camera: bool,
    pub v_ego_cluster: f64,
}

/// carrot `navi_limit_display`: (HDA set speed, Navi_SCC_Camera_Act), as the stock car.
/// Set speed at the limit: both green. A camera holds the car at the limit: only AUTO
/// green (2). Else white (1). None keeps what the radar sends.
pub fn display(i: &Display, holding: &mut bool) -> (f64, Option<f64>) {
    let applies = i.enabled
        && i.valid
        && matches!(i.camera_act, Some(act) if act == 1. || act == 2.)
        && i.metric
        && i.limit > 0.
        && i.driver_set > 0.
        && i.driver_set < 255.;
    let (driver_set, shown) = (i.driver_set.round_ties_even(), i.shown.round_ties_even());
    let matches = driver_set == i.limit && shown == i.limit;
    if !applies || matches {
        *holding = false;
        return if applies {
            (i.limit, Some(1.))
        } else {
            (0., None)
        };
    }
    // Behind a slower car it stays white. Two margins, so that it does not flicker.
    let margin = if *holding { 5. } else { 2. };
    *holding = i.camera
        && i.limit - 1. <= shown
        && shown < driver_set
        && i.v_ego_cluster * 3.6 >= shown - margin;
    (0., Some(if *holding { 2. } else { 1. }))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slowing(limit: f64, driver_set: f64, kph: f64, camera: bool) -> Display {
        Display {
            enabled: true,
            valid: true,
            camera_act: Some(1.),
            metric: true,
            limit,
            driver_set,
            shown: limit,
            camera,
            v_ego_cluster: kph / 3.6,
        }
    }

    /// The cases of carrot test_navi_limit_display.py.
    #[test]
    fn the_colours_are_those_of_the_stock_car() {
        let mut holding = false;
        for limit in [70., 80., 100., 110.] {
            let i = slowing(limit, limit, limit - 20., false);
            assert_eq!(display(&i, &mut holding), (limit, Some(1.)));
        }
        for set in [79., 81., 82., 90.] {
            let mut i = slowing(80., set, set, false);
            i.shown = set;
            assert_eq!(display(&i, &mut holding), (0., Some(1.)));
        }
        // Kona EV log: set 82, a camera of 70, the shown speed goes 82 -> 70 -> 82.
        for (shown, kph, act) in [
            (82., 80., 1.),
            (81., 82., 2.),
            (77., 82., 2.),
            (73., 80., 2.),
            (70., 78., 2.),
            (70., 70., 2.),
            (82., 70., 1.),
            // A slower car ahead: on above 68, off below 65.
            (70., 67., 1.),
            (70., 68.5, 2.),
            (70., 66., 2.),
            (70., 64., 1.),
        ] {
            let mut i = slowing(70., 82., kph, true);
            i.shown = shown;
            assert_eq!(display(&i, &mut holding), (0., Some(act)), "{shown} {kph}");
        }
        for change in [
            (|i| i.limit = 0.) as fn(&mut Display),
            |i| i.camera_act = Some(0.),
            |i| i.camera_act = Some(3.),
            |i| i.camera_act = None,
            |i| i.metric = false,
            |i| i.enabled = false,
            |i| i.valid = false,
            |i| i.driver_set = 255.,
        ] {
            let mut i = slowing(70., 70., 70., true);
            change(&mut i);
            holding = true;
            assert_eq!(display(&i, &mut holding), (0., None));
            assert!(!holding);
        }
    }
}
