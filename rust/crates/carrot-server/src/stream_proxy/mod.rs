mod history;
mod http;
mod summary;
use crate::Error;
pub use history::History;
pub use http::handle;
use std::time::Duration;

pub struct Service {
    target: String,
    client: reqwest::Client,
    pub history: History,
}
impl Service {
    pub fn new(target: String) -> Result<Self, Error> {
        let client = reqwest::Client::builder()
            .cookie_store(true)
            .timeout(Duration::from_secs(5))
            .build()
            .map_err(|error| Error::Source(error.to_string()))?;
        Ok(Self {
            target,
            client,
            history: History::default(),
        })
    }
    pub fn original() -> Result<Self, Error> {
        Self::new("http://127.0.0.1:5001/stream".into())
    }
}
