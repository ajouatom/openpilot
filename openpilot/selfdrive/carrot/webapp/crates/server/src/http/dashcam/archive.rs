//! Stream selected catalog files without staging an archive on disk.
use axum::{body::Body, http::header, response::Response};
use carrot_platform::{dashcam::DownloadFile, transfer::Transfer};
use carrot_protocol::ErrorCode;
use futures_util::stream::poll_fn;
use std::io::{self, Read, Write};
use tokio::sync::mpsc;

const BLOCK: u64 = 512;
const END: u64 = 2 * BLOCK;
type Sender = mpsc::Sender<io::Result<Vec<u8>>>;

fn padding(size: u64) -> u64 {
    (BLOCK - size % BLOCK) % BLOCK
}

fn tar_length(files: &[DownloadFile]) -> Result<u64, ErrorCode> {
    files.iter().try_fold(END, |total, file| {
        // POSIX ustar name and octal size fields. Never truncate an identifier.
        if file.segment.len() + 1 + file.name.len() > 100 || file.size > 0o77_777_777_777 {
            return Err(ErrorCode::InvalidRequest);
        }
        total
            .checked_add(BLOCK + file.size + padding(file.size))
            .ok_or(ErrorCode::InvalidRequest)
    })
}

fn tar_header(segment: &str, name: &str, size: u64) -> Vec<u8> {
    let mut block = vec![0; BLOCK as usize];
    let path = format!("{segment}/{name}");
    block[..path.len()].copy_from_slice(path.as_bytes());
    block[100..107].copy_from_slice(b"0000644");
    block[108..115].fill(b'0');
    block[116..123].fill(b'0');
    block[124..135].copy_from_slice(format!("{size:011o}").as_bytes());
    block[136..147].fill(b'0');
    block[148..156].fill(b' ');
    block[156] = b'0';
    block[257..263].copy_from_slice(b"ustar\0");
    block[263..265].copy_from_slice(b"00");
    let sum: u32 = block.iter().map(|&b| u32::from(b)).sum();
    block[148..156].copy_from_slice(format!("{sum:06o}\0 ").as_bytes());
    block
}

fn send(tx: &Sender, bytes: Vec<u8>) -> io::Result<()> {
    tx.blocking_send(Ok(bytes))
        .map_err(|_| io::ErrorKind::BrokenPipe.into())
}

// Transfer checks EOF and the source identity *after* flushing its writer.
// Keep the last chunk private until then, so a failed check can never fulfill
// Content-Length, even for an unframed single-file response.
struct VerifiedWriter<'a> {
    tx: &'a Sender,
    pending: Option<Vec<u8>>,
}

impl Write for VerifiedWriter<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if let Some(chunk) = self.pending.take() {
            send(self.tx, chunk)?;
        }
        self.pending = Some(bytes.to_vec());
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn copy_verified(tx: &Sender, transfer: Transfer<impl Read>) -> io::Result<()> {
    let mut writer = VerifiedWriter { tx, pending: None };
    transfer
        .copy_to(&mut writer, |_| !tx.is_closed())
        .map_err(|_| io::Error::other("incomplete dashcam download"))?;
    if let Some(chunk) = writer.pending {
        send(tx, chunk)?;
    }
    Ok(())
}

fn write_files(tx: &Sender, files: Vec<DownloadFile>) -> io::Result<()> {
    let tar = files.len() > 1;
    for file in files {
        if tx.is_closed() {
            return Err(io::ErrorKind::BrokenPipe.into());
        }
        let transfer = file
            .transfer()
            .map_err(|_| io::Error::other("dashcam source unavailable"))?;
        if tar {
            send(tx, tar_header(&file.segment, file.name, file.size))?;
        }
        copy_verified(tx, transfer)?;
        if tar && padding(file.size) != 0 {
            send(tx, vec![0; padding(file.size) as usize])?;
        }
    }
    if tar {
        send(tx, vec![0; END as usize])?;
    }
    Ok(())
}

pub(super) fn serve(files: Vec<DownloadFile>, head: bool) -> Result<Response, ErrorCode> {
    let first = files.first().ok_or(ErrorCode::InvalidRequest)?;
    let (mime, filename, len) = if files.len() == 1 {
        (
            "application/octet-stream",
            format!("{}--{}", first.segment, first.name),
            first.size,
        )
    } else {
        (
            "application/x-tar",
            format!("{}--{}-files.tar", first.segment, files.len()),
            tar_length(&files)?,
        )
    };
    let body = if head {
        Body::empty()
    } else {
        // Only one queued chunk. Dropping the body also wakes a blocked sender.
        let (tx, mut rx) = mpsc::channel(1);
        tokio::task::spawn_blocking(move || {
            if let Err(error) = write_files(&tx, files) {
                let _ = tx.blocking_send(Err(error));
            }
        });
        Body::from_stream(poll_fn(move |cx| rx.poll_recv(cx)))
    };
    Response::builder()
        .header(header::CONTENT_TYPE, mime)
        .header(header::CONTENT_LENGTH, len)
        .header(
            header::CONTENT_DISPOSITION,
            format!("attachment; filename=\"{filename}\""),
        )
        .header(header::CACHE_CONTROL, "no-store")
        .header(header::X_CONTENT_TYPE_OPTIONS, "nosniff")
        .body(body)
        .map_err(|_| ErrorCode::Unavailable)
}

#[cfg(test)]
mod tests;
