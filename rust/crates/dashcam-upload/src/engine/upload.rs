use super::{catalog, lock, source_error, worker, Context, Error, Progress};
use crate::{catalog::SourceFile, worker::Event};
use openpilot_web_upload::{FolderUpload, Observer};
use serde_json::{json, Value};
use std::sync::atomic::Ordering;

pub(super) fn upload_one(
    context: &Context,
    index: usize,
    prepared: &Result<Vec<SourceFile>, String>,
) -> Result<(), Error> {
    if context.canceled.load(Ordering::Acquire) {
        return Ok(());
    }
    let bytes = lock(&context.transfer)?.total_bytes;
    let total = context.segments.len();
    let segment = &context.segments[index];
    let label = format!("[{}/{}] {segment}", index + 1, total);
    context.append(label.clone())?;
    let files = prepared.as_ref().map_or(&[][..], Vec::as_slice);
    let result = (|| -> Result<bool, String> {
        if let Err(error) = prepared {
            return Err(error.clone());
        }
        let directory =
            catalog::segment_dir(&context.settings.root, segment).map_err(source_error)?;
        let mut transport_error = None;
        let mut should_cancel = || {
            if let Err(error) = context.output.emit(Event::Touch) {
                transport_error = Some(error);
                return true;
            }
            context.canceled.load(Ordering::Acquire)
        };
        let mut progress =
            |event: openpilot_web_upload::Progress<'_>| -> Result<(), openpilot_web_upload::Error> {
                let update = || -> Result<(), Error> {
                    let mut transfer = lock(&context.transfer)?;
                    let key = (index, event.filename.to_owned());
                    let previous = transfer.by_file.get(&key).copied().unwrap_or(0);
                    let current = previous.max(event.sent.min(event.size));
                    transfer.by_file.insert(key, current);
                    transfer.logical += current - previous;
                    transfer.transmitted += event.chunk as u64;
                    let now = worker::clock().monotonic;
                    let sent = transfer.transmitted;
                    transfer.samples.push_back((now, sent));
                    while transfer.samples.len() > 2
                        && transfer
                            .samples
                            .front()
                            .is_some_and(|(at, _)| now - at > 3.0)
                    {
                        transfer.samples.pop_front();
                    }
                    let (sample_time, sample_bytes) = transfer
                        .samples
                        .front()
                        .copied()
                        .ok_or_else(|| Error::Runtime("speed sample unavailable".into()))?;
                    let rate = ((sent - sample_bytes) as f64 / (now - sample_time).max(0.001))
                        .round_ties_even();
                    let logical = transfer.logical.min(bytes);
                    context.progress(Progress {
                        percent: Some(transfer.percent(total, bytes)),
                        phase: Some("uploading".into()),
                        phase_current: Some(if bytes > 0 {
                            logical
                        } else {
                            transfer.completed as u64
                        } as i64),
                        phase_total: Some(if bytes > 0 { bytes } else { total as u64 } as i64),
                        bytes_current: Some(logical as i64),
                        bytes_total: Some(bytes as i64),
                        bytes_per_second: Some(rate as i64),
                        ..Progress::default()
                    })
                };
                update().map_err(|error| openpilot_web_upload::Error::Source(error.to_string()))
            };
        let filenames = files
            .iter()
            .map(|file| file.name.clone())
            .collect::<Vec<_>>();
        let mut observer = Observer {
            cancel: Some(&mut should_cancel),
            progress: Some(&mut progress),
        };
        let result = if let Some(drive) = &context.drive {
            drive.upload_folder(
                openpilot_web_upload::LocalFiles {
                    folder: &directory,
                    names: &filenames,
                },
                &catalog::route_name(segment),
                segment,
                &mut observer,
            )
        } else if let Some(webdav) = &context.webdav {
            let car = context
                .settings
                .metadata
                .get("carName")
                .and_then(Value::as_str)
                .filter(|s| !s.is_empty())
                .unwrap_or("none");
            webdav.upload_folder(
                openpilot_web_upload::LocalFiles {
                    folder: &directory,
                    names: &filenames,
                },
                openpilot_web_upload::RouteSegment {
                    directory: &format!("{car} {}", context.device),
                    name: segment,
                },
                &mut observer,
            )
        } else {
            FolderUpload {
                local_folder: &directory,
                directory: &context.device,
                remote_path: segment,
                base_url: &context.settings.base_url,
                token: &context.settings.token,
                filenames: Some(&filenames),
            }
            .run(&mut observer)
        }
        .map_err(|error| error.to_string());
        if let Some(error) = transport_error {
            return Err(error.to_string());
        }
        result
    })();
    if result.is_err() && context.canceled.load(Ordering::Acquire) {
        return Ok(());
    }
    // a Drive segment sits in its route folder (a failed one keeps my Python's flat path)
    let route = catalog::route_name(segment);
    let remote_path = if context.drive.is_some() && result.is_ok() {
        format!("{}{route}/{segment}", context.remote)
    } else {
        format!("{}{segment}", context.remote)
    };
    let mut item = json!({"segment":segment,"route":route,"segmentIndex":catalog::segment_index(segment),"ok":result.as_ref().is_ok_and(|ok|*ok),"remotePath":remote_path,"files":files});
    match result {
        Ok(_) => context.append(format!("{label} OK"))?,
        Err(error) => {
            item["error"] = json!(error);
            context.append(format!("{label} FAILED: {error}"))?;
        }
    }
    let mut transfer = lock(&context.transfer)?;
    transfer.results[index] = Some(item);
    transfer.completed += 1;
    context.output.emit(Event::Partial {
        results: transfer.results(),
    })?;
    context.progress(Progress {
        message: Some(format!("Uploaded {}/{total}", transfer.completed)),
        current: Some(transfer.completed as i64),
        total: Some(total as i64),
        percent: Some(transfer.percent(total, bytes)),
        phase: Some("uploading".into()),
        phase_current: Some(if bytes > 0 {
            transfer.logical.min(bytes)
        } else {
            transfer.completed as u64
        } as i64),
        phase_total: Some(if bytes > 0 { bytes } else { total as u64 } as i64),
        ..Progress::default()
    })
}
