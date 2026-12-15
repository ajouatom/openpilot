//! Source: features/dashcam/{catalog,paths,read_state,routes}.py; catalogue/read-state HTTP subset.
mod cache;
pub mod catalog;
mod download_http;
mod download_range;
mod download_stream;
#[cfg(test)]
mod download_tests;
mod file_routes;
mod http;
mod media;
mod media_http;
mod media_images;
mod media_video;
mod metadata;
mod mime;
mod pages;
pub mod paths;
mod raw_files;
pub mod read_state;
mod recordings;
mod report;
mod report_http;
mod selectors;
mod upload_health;
mod upload_health_http;
mod upload_http;
mod upload_http_parse;
mod upload_http_service;
mod upload_sync;
mod upload_sync_http;

pub use cache::Service;
pub(crate) use download_http::dispatch as download_dispatch;
pub use file_routes::{handle as metadata_handle, matches as metadata_matches, MetadataFiles};
pub use http::{handle, matches};
pub use media::Media;
pub use media_http::{handle as media_handle, matches as media_matches};
pub use report::build as build_report;
pub use report_http::{handle as report_handle, matches as report_matches};
pub use upload_health::UploadHealth;
pub use upload_health_http::{handle as health_handle, matches as health_matches};
pub use upload_http::{handle as upload_handle, matches as upload_matches};
pub use upload_http_service::Uploads;
pub use upload_sync::{SyncState, SyncUploads};
pub use upload_sync_http::{handle as sync_upload_handle, matches as sync_upload_matches};

use crate::Error;

#[derive(Debug, thiserror::Error)]
pub enum Failure {
    #[error("{message}")]
    Http { status: u16, message: String },
    #[error("invalid recent segment")]
    InvalidRecent,
    #[error(transparent)]
    Runtime(#[from] Error),
}
impl Failure {
    pub(super) fn http(status: u16, message: &str) -> Self {
        Self::Http {
            status,
            message: message.into(),
        }
    }
}
