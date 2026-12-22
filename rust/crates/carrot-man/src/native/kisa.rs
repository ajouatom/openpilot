use crate::{
    native::{
        actor::{Action, Handle},
        config::Config,
    },
    serv::CarrotServ,
    Error,
};
use std::{collections::BTreeMap, net::UdpSocket, sync::atomic::Ordering, thread, time::Duration};

#[derive(Clone, Debug)]
enum Value {
    Integer(i64),
    Text(String),
}
#[derive(Clone, Debug)]
pub struct Kisa {
    values: BTreeMap<String, Value>,
}
fn parse(bytes: &[u8]) -> Kisa {
    let mut values = BTreeMap::new();
    if let Ok(text) = std::str::from_utf8(bytes) {
        for part in text.split('/') {
            if let Some((key, value)) = part.split_once(':') {
                let value = value
                    .trim()
                    .parse::<i64>()
                    .map(Value::Integer)
                    .unwrap_or_else(|_| Value::Text(value.into()));
                values.insert(key.into(), value);
            }
        }
    }
    Kisa { values }
}

pub fn apply_kisa(serv: &mut CarrotServ, data: Kisa) -> Result<(), Error> {
    if crate::wire::external_route_connected(serv) {
        // c5bbdfd8f: a connected Carrot route app owns speed and guidance.
        return Ok(());
    }
    if serv.nav.active_kisa_count == 0 {
        serv.road_limit_valid = false; // a new connection has not said one yet
    }
    serv.nav.active_kisa_count = 100;
    if let Some(value) = data.values.get("kisawazeroadspdlimit") {
        let Value::Integer(limit) = value else {
            return Err(Error::Contract("KISA road limit is not numeric"));
        };
        let limit = num_traits::ToPrimitive::to_f64(limit)
            .ok_or(Error::Contract("KISA speed conversion"))?;
        serv.road_limit_valid = limit > 0.;
        if serv.road_limit_valid {
            serv.nav.road_limit = if serv.settings.is_metric {
                limit
            } else {
                limit * 1.609344
            };
        }
    }
    if let Some(value) = data.values.get("kisawazeroadname") {
        serv.nav.road_name = match value {
            Value::Integer(value) => value.to_string(),
            Value::Text(value) => value.clone(),
        };
    }
    if let (Some(report), Some(distance)) = (
        data.values.get("kisawazereportid"),
        data.values.get("kisawazealertdist"),
    ) {
        let (Value::Text(report), Value::Text(distance)) = (report, distance) else {
            return Err(Error::Contract("KISA report and distance must be text"));
        };
        let distance = distance.to_lowercase();
        let digits: String = distance
            .chars()
            .skip_while(|c| !c.is_ascii_digit())
            .take_while(char::is_ascii_digit)
            .collect();
        let distance = digits.parse::<i64>().unwrap_or(0);
        let distance = num_traits::ToPrimitive::to_f64(&distance).unwrap_or(0.);
        let distance = if serv.settings.is_metric {
            distance
        } else {
            (distance * 0.3048).trunc()
        };
        let kind = if report.contains("camera") {
            101
        } else if report.contains("police") {
            100
        } else {
            -1
        };
        if kind >= 0 {
            serv.nav.speed_limit = if serv.nav.road_limit > 0. {
                serv.nav.road_limit * serv.settings.safety_factor
            } else {
                0.
            };
            serv.nav.speed_distance = distance;
            serv.nav.speed_type = kind;
        }
    }
    Ok(())
}

pub fn run(config: Config, handle: Handle) {
    while !handle.stop.load(Ordering::Relaxed) {
        let result = (|| {
            let socket = UdpSocket::bind((config.bind, config.kisa_port))?;
            socket.set_broadcast(true)?;
            socket.set_read_timeout(Some(Duration::from_secs(10)))?;
            while !handle.stop.load(Ordering::Relaxed) {
                let mut bytes = [0; 4096];
                match socket.recv_from(&mut bytes) {
                    Ok((0, _)) => break,
                    Ok((length, _)) => {
                        if let Err(error) = handle.call(Action::Kisa(parse(&bytes[..length]))) {
                            eprintln!("carrot_man KISA data: {error}");
                        }
                    }
                    Err(error)
                        if matches!(
                            error.kind(),
                            std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                        ) =>
                    {
                        thread::sleep(Duration::from_secs(1))
                    }
                    Err(error) => return Err(Error::Io(error)),
                }
            }
            Ok::<_, Error>(())
        })();
        if let Err(error) = result {
            eprintln!("carrot_man KISA retry: {error}");
            thread::sleep(Duration::from_secs(2));
        } else {
            thread::sleep(Duration::from_secs(1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{apply_kisa, parse, CarrotServ};

    #[test]
    fn a_road_without_a_limit_is_unknown_and_not_the_last_one() {
        let mut s = CarrotServ::new(serde_json::from_value(serde_json::json!({"bump_speed":22.,"bump_time":5.,"bump_end_distance":6.,"control_end":6.,"rear_hold_distance":100.,"control_mode":2,"vehicle_can_control":1,"school_control":true,"camera_control_mode":1,"safety_factor":1.,"deceleration":1.35,"countdown_mode":2,"turn_speed_mode":0,"map_turn_factor":0.,"auto_turn_speed":0.,"auto_turn_map_change":0,"auto_turn_control":0,"auto_turn_end":0.,"curve_lower_limit":30.,"is_metric":true,"road_limit_offset":-1.,"curve_factor":0.,"language":"en"})).unwrap());
        for (packet, limit, valid) in [
            ("kisawazeroadspdlimit:60", 60., true),
            ("kisawazeroadname:A", 60., true),
            ("kisawazeroadspdlimit:0", 60., false),
            ("kisawazeroadspdlimit:-1", 60., false),
            ("kisawazeroadspdlimit:50", 50., true),
        ] {
            apply_kisa(&mut s, parse(packet.as_bytes())).unwrap();
            assert_eq!(
                (s.nav.road_limit, s.road_limit_valid),
                (limit, valid),
                "{packet}"
            );
        }
        // Back after a silence: nothing is known until it says so.
        s.nav.active_kisa_count = 0;
        apply_kisa(&mut s, parse(b"kisawazeroadname:B")).unwrap();
        assert!(!s.road_limit_valid);
    }
}
