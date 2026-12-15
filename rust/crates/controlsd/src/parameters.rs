use crate::Error;
use openpilot_params::Params;

pub trait Parameters {
    fn integer(&mut self, key: &'static str) -> Result<i32, Error>;
    fn float(&mut self, key: &'static str) -> Result<f64, Error>;
    fn boolean(&mut self, key: &'static str) -> Result<bool, Error>;
    fn string(&mut self, key: &'static str) -> Result<Option<String>, Error>;
    fn put_integer(&mut self, key: &'static str, value: i32) -> Result<(), Error>;
    fn put_boolean(&mut self, key: &'static str, value: bool) -> Result<(), Error>;
}
pub fn raw(params: &Params, key: &str) -> Result<Vec<u8>, Error> {
    match params.get(key) {
        Ok(value) => Ok(value.unwrap_or_default()),
        Err(openpilot_params::Error::Io(_)) => Ok(Vec::new()),
        Err(error) => Err(error.into()),
    }
}
#[cfg(feature = "native")]
impl Parameters for Params {
    // A stored value that is not a number reads as 0, like a missing one:
    // a single corrupt setting must not fail every control frame.
    fn integer(&mut self, key: &'static str) -> Result<i32, Error> {
        self.get_scalar_or_default(key, |v| openpilot_beepd::integer(v).unwrap_or(0))
            .map_err(Error::from)
    }
    fn float(&mut self, key: &'static str) -> Result<f64, Error> {
        self.get_scalar_or_default(key, |bytes| {
            openpilot_calibrationd::parameters::parse_float(bytes).unwrap_or(0.)
        })
        .map_err(Error::from)
    }
    fn boolean(&mut self, key: &'static str) -> Result<bool, Error> {
        match self.get_bool(key) {
            Ok(value) => Ok(value),
            Err(openpilot_params::Error::Io(_)) => Ok(false),
            Err(error) => Err(error.into()),
        }
    }
    fn string(&mut self, key: &'static str) -> Result<Option<String>, Error> {
        let bytes = raw(self, key)?;
        if bytes.is_empty() {
            return Ok(None);
        }
        Ok(Some(
            String::from_utf8(bytes).map_err(|_| Error::Contract("non-UTF8 Params string"))?,
        ))
    }
    fn put_integer(&mut self, key: &'static str, value: i32) -> Result<(), Error> {
        match self.put(key, value.to_string().as_bytes()) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
    fn put_boolean(&mut self, key: &'static str, value: bool) -> Result<(), Error> {
        match self.put_bool(key, value) {
            Ok(()) | Err(openpilot_params::Error::Io(_)) => Ok(()),
            Err(error) => Err(error.into()),
        }
    }
}
