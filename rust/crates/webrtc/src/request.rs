use crate::{video::ipc::Camera, Error};
use openpilot_logmessaged::{JsonValue, JsonView};
use openpilot_msgq::VisionStream;

#[derive(Clone, PartialEq, Eq)]
pub(crate) struct ClientKey(Vec<u32>);

pub(crate) struct StreamRequest {
    pub sdp: String,
    pub cameras: Vec<Camera>,
    pub incoming: Vec<String>,
    pub outgoing: Vec<String>,
    pub client: Vec<u32>,
    pub device: Vec<u32>,
    pub takeover: bool,
    pub carrot_state: bool,
}

pub(crate) fn truth(value: &JsonValue) -> bool {
    match value.view() {
        JsonView::Null => false,
        JsonView::Bool(value) => value,
        JsonView::Integer(value) => value != "0",
        JsonView::Float(value) => value != 0.0,
        JsonView::Text(value) => !value.is_empty(),
        JsonView::Array(value) => !value.is_empty(),
        JsonView::Object(value) => !value.is_empty(),
    }
}

fn strings(value: Option<JsonValue>) -> Result<Vec<String>, Error> {
    let Some(value) = value else {
        return Ok(Vec::new());
    };
    let JsonView::Array(values) = value.view() else {
        return Err(Error::Contract("expected string list"));
    };
    values
        .iter()
        .map(|value| {
            value
                .to_utf8()
                .ok_or(Error::Contract("expected UTF-8 string"))
        })
        .collect()
}

fn whitespace(value: u32) -> bool {
    char::from_u32(value)
        .is_some_and(|value| value.is_whitespace() || matches!(value, '\u{1c}'..='\u{1f}'))
}

fn strip(points: &[u32]) -> &[u32] {
    let start = points
        .iter()
        .position(|point| !whitespace(*point))
        .unwrap_or(points.len());
    let end = points
        .iter()
        .rposition(|point| !whitespace(*point))
        .map_or(start, |index| index + 1);
    &points[start..end]
}

fn normalize(value: Option<JsonValue>) -> Result<Vec<u32>, Error> {
    let Some(value) = value.filter(truth) else {
        return Ok(Vec::new());
    };
    let source = openpilot_runtime_version::python_str(&value)?;
    let mut result = String::new();
    let mut bad = false;
    for point in strip(&source) {
        if let Some(value) = char::from_u32(*point)
            .filter(|value| value.is_ascii_alphanumeric() || matches!(value, '.' | '_' | ':' | '-'))
        {
            result.push(value);
            bad = false;
        } else if !bad {
            result.push('-');
            bad = true;
        }
    }
    Ok(result
        .trim_matches('-')
        .chars()
        .take(128)
        .map(u32::from)
        .collect())
}

impl StreamRequest {
    pub fn parse(source: &str, carrot: bool) -> Result<Self, Error> {
        let input = JsonValue::parse(source)?;
        let sdp = input
            .get("sdp")
            .and_then(|value| value.to_utf8())
            .ok_or(Error::Contract("missing SDP"))?;
        let cameras = strings(Some(
            input
                .get("cameras")
                .ok_or(Error::Contract("missing cameras"))?,
        ))?
        .iter()
        .map(|camera| Camera::parse(camera))
        .collect::<Result<Vec<_>, _>>()?;
        // Carrot Vision has no login, so anyone on the network could watch the
        // cabin. It serves the road camera instead (#637 review); the reply's
        // "camera" field tells the page what it got.
        let cameras = if carrot {
            cameras
                .into_iter()
                .map(|camera| match camera {
                    Camera::Driver => Camera::Road,
                    other => other,
                })
                .collect()
        } else {
            cameras
        };
        let client = if carrot {
            normalize(input.get("client_id"))?
        } else {
            input.get("client_id").map_or(Ok(Vec::new()), |value| {
                openpilot_runtime_version::python_str(&value)
            })?
        };
        Ok(Self {
            sdp,
            cameras,
            incoming: strings(input.get("bridge_services_in"))?,
            outgoing: strings(input.get("bridge_services_out"))?,
            client,
            device: if carrot {
                normalize(input.get("device_id"))?
            } else {
                Vec::new()
            },
            takeover: input.get("takeover").is_some_and(|value| truth(&value)),
            carrot_state: input.get("carrot_state").is_some_and(|value| truth(&value)),
        })
    }

    pub fn vision_camera(&self, carrot: bool) -> Result<Option<Camera>, Error> {
        if !carrot {
            return Ok(None);
        }
        match self.cameras.as_slice() {
            [] => Ok(None),
            [camera] => Ok(Some(*camera)),
            _ => Err(Error::Contract("Carrot Vision requires a single camera")),
        }
    }

    pub fn use_available_camera(&mut self, streams: &[VisionStream]) {
        let requested = match self.cameras.as_slice() {
            [Camera::Driver] => VisionStream::Driver,
            [Camera::WideRoad] => VisionStream::WideRoad,
            _ => return,
        };
        if streams.contains(&VisionStream::Road) && !streams.contains(&requested) {
            self.cameras[0] = Camera::Road;
        }
    }

    pub fn key(&self, remote: &str) -> ClientKey {
        let client = if self.device.is_empty() {
            &self.client
        } else {
            &self.device
        };
        let normalized: Vec<_> = strip(client).iter().take(128).copied().collect();
        if normalized.is_empty() {
            ClientKey(format!("remote:{remote}").chars().map(u32::from).collect())
        } else {
            ClientKey("client:".chars().map(u32::from).chain(normalized).collect())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_camera_falls_back_before_creating_the_subscriber() -> Result<(), Error> {
        for (name, stream) in [("wideRoad", VisionStream::WideRoad)] {
            let mut request =
                StreamRequest::parse(&format!(r#"{{"sdp":"","cameras":["{name}"]}}"#), true)?;
            let expected = Camera::parse(name)?;
            request.use_available_camera(&[]);
            assert_eq!(request.vision_camera(true)?, Some(expected));
            request.use_available_camera(&[VisionStream::Road, stream]);
            assert_eq!(request.vision_camera(true)?, Some(expected));
            request.use_available_camera(&[VisionStream::Road]);
            assert_eq!(request.vision_camera(true)?, Some(Camera::Road));
            assert_eq!(request.cameras, [Camera::Road]);
        }
        Ok(())
    }

    #[test]
    fn front_cameras_share_the_carrot_vision_slot() -> Result<(), Error> {
        let road = StreamRequest::parse(
            r#"{"sdp":"","cameras":["road"],"device_id":"viewer"}"#,
            true,
        )?;
        let wide = StreamRequest::parse(
            r#"{"sdp":"","cameras":["wideRoad"],"device_id":"viewer"}"#,
            true,
        )?;
        assert_eq!(road.vision_camera(true)?, Some(Camera::Road));
        assert_eq!(wide.vision_camera(true)?, Some(Camera::WideRoad));
        assert!(road.key("10.0.0.1") == wide.key("10.0.0.2"));

        let both = StreamRequest::parse(r#"{"sdp":"","cameras":["road","wideRoad"]}"#, true)?;
        assert!(both.vision_camera(true).is_err());
        assert_eq!(both.vision_camera(false)?, None);

        let driver = StreamRequest::parse(
            r#"{"sdp":"","cameras":["driver"],"device_id":"viewer"}"#,
            true,
        )?;
        assert_eq!(driver.vision_camera(true)?, Some(Camera::Road));
        assert_eq!(driver.cameras, [Camera::Road]);
        assert!(road.key("10.0.0.1") == driver.key("10.0.0.3"));
        // Outside Carrot Vision (the comma stream) the driver camera is kept.
        let stream = StreamRequest::parse(r#"{"sdp":"","cameras":["driver"]}"#, false)?;
        assert_eq!(stream.cameras, [Camera::Driver]);

        let road_driver = StreamRequest::parse(r#"{"sdp":"","cameras":["road","driver"]}"#, true)?;
        assert!(road_driver.vision_camera(true).is_err());
        assert_eq!(road_driver.vision_camera(false)?, None);
        Ok(())
    }
}
