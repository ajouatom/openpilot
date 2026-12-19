use super::{
    download_range::{Manifest, Omission, Plan},
    recordings::Folder,
};
use crate::http::ResponseBody;
use bytes::Bytes;
use http_body_util::{BodyExt, StreamBody};
use hyper::body::Frame;
use std::{io, os::unix::fs::MetadataExt, path::PathBuf};
use tokio::{fs::File, io::AsyncReadExt, sync::mpsc};

const BLOCK: usize = 512;
const ZEROES: &[u8] = &[0; 2 * BLOCK];
const CHUNK: usize = 256 * 1024;

async fn read_chunk(file: &mut File, remaining: &mut u64) -> io::Result<Bytes> {
    let mut bytes = vec![0; (*remaining).min(CHUNK as u64) as usize];
    let read = file.read(&mut bytes).await?;
    if read == 0 {
        return Err(io::Error::new(
            io::ErrorKind::UnexpectedEof,
            "recording truncated during download",
        ));
    }
    *remaining -= read as u64;
    bytes.truncate(read);
    Ok(Bytes::from(bytes))
}

pub(super) fn recording(file: File, count: u64) -> ResponseBody {
    let stream =
        futures_util::stream::try_unfold((file, count), |(mut file, mut remaining)| async move {
            if remaining == 0 {
                return Ok(None);
            }
            let bytes = read_chunk(&mut file, &mut remaining).await?;
            Ok(Some((Frame::data(bytes), (file, remaining))))
        });
    StreamBody::new(stream).boxed_unsync()
}

pub(super) fn archive(root: PathBuf, plan: Plan) -> ResponseBody {
    let (sender, receiver) = mpsc::channel(1);
    tokio::spawn(async move {
        let writer = TarWriter(sender);
        // Cancellation must also stop a run of missing files, when there is
        // no pending send to notice the receiver has gone away.
        tokio::select! {
            () = writer.0.closed() => {}
            result = writer.write_archive(root, plan) => {
                if let Err(error) = result {
                    let _ = writer.0.send(Err(error)).await;
                }
            }
        }
    });
    let stream = futures_util::stream::unfold(receiver, |mut receiver| async {
        receiver
            .recv()
            .await
            .map(|result| (result.map(Frame::data), receiver))
    });
    StreamBody::new(stream).boxed_unsync()
}

struct TarWriter(mpsc::Sender<io::Result<Bytes>>);

impl TarWriter {
    async fn send(&self, bytes: Bytes) -> io::Result<()> {
        self.0
            .send(Ok(bytes))
            .await
            .map_err(|_| io::Error::new(io::ErrorKind::BrokenPipe, "download disconnected"))
    }

    async fn padding(&self, size: u64) -> io::Result<()> {
        let remainder = size % BLOCK as u64;
        if remainder != 0 {
            self.send(Bytes::from_static(&ZEROES[..BLOCK - remainder as usize]))
                .await?;
        }
        Ok(())
    }

    async fn header(&self, name: &str, size: u64, mtime: i64) -> io::Result<()> {
        if name.len() > 100 {
            // GNU long-name entry for paths that exceed the base header field.
            let long_size = name.len() as u64 + 1;
            self.send(tar_header(b"././@LongLink", long_size, 0, b'L'))
                .await?;
            let mut long_name = name.as_bytes().to_vec();
            long_name.push(0);
            self.send(Bytes::from(long_name)).await?;
            self.padding(long_size).await?;
        }
        self.send(tar_header(name.as_bytes(), size, mtime, b'0'))
            .await
    }

    async fn write_archive(&self, root: PathBuf, mut plan: Plan) -> io::Result<()> {
        let mut omitted = Vec::new();
        plan.bytes = 0;
        for segment in &mut plan.segments {
            for &kind in &plan.kinds {
                let Some(&name) = segment.files.get(kind) else {
                    continue;
                };
                let directory = segment.segment.clone();
                let root = root.clone();
                let source = tokio::task::spawn_blocking(move || {
                    Folder::completed(&root, &directory)?.open_file(name)
                })
                .await
                .map_err(io::Error::other)?;
                let Ok((file, metadata)) = source else {
                    segment.files.remove(kind);
                    segment.missing.push(kind);
                    omitted.push(Omission {
                        segment: segment.segment.clone(),
                        kind,
                        file: name,
                    });
                    continue;
                };
                let mut file = File::from_std(file);
                let size = metadata.len();
                self.header(
                    &format!("{}/{name}", segment.segment),
                    size,
                    metadata.mtime(),
                )
                .await?;
                let mut remaining = size;
                while remaining > 0 {
                    self.send(read_chunk(&mut file, &mut remaining).await?)
                        .await?;
                }
                self.padding(size).await?;
                plan.bytes += size;
            }
        }
        if !omitted.is_empty() {
            plan.summarize();
        }
        let manifest = serde_json::to_vec_pretty(&Manifest {
            plan,
            omitted_while_streaming: omitted,
        })?;
        let size = manifest.len() as u64;
        self.header("manifest.json", size, 0).await?;
        self.send(Bytes::from(manifest)).await?;
        self.padding(size).await?;
        self.send(Bytes::from_static(ZEROES)).await
    }
}

fn tar_number(field: &mut [u8], value: i128) {
    if value >= 0 {
        let octal = format!("{value:0width$o}", width = field.len() - 1);
        if octal.len() < field.len() {
            field[..octal.len()].copy_from_slice(octal.as_bytes());
            return;
        }
    }
    // GNU TAR uses signed base-256 for values that do not fit in octal.
    let bytes = value.to_be_bytes();
    field.copy_from_slice(&bytes[bytes.len() - field.len()..]);
    field[0] |= 0x80;
}

fn tar_header(name: &[u8], size: u64, mtime: i64, kind: u8) -> Bytes {
    let mut header = [0; BLOCK];
    let name = &name[..name.len().min(100)];
    header[..name.len()].copy_from_slice(name);
    tar_number(&mut header[100..108], 0o644);
    tar_number(&mut header[108..116], 0);
    tar_number(&mut header[116..124], 0);
    tar_number(&mut header[124..136], i128::from(size));
    tar_number(&mut header[136..148], i128::from(mtime));
    header[148..156].fill(b' ');
    header[156] = kind;
    header[257..265].copy_from_slice(b"ustar  \0");
    let checksum: u32 = header.iter().map(|&byte| u32::from(byte)).sum();
    header[148..154].copy_from_slice(format!("{checksum:06o}").as_bytes());
    header[154] = 0;
    Bytes::copy_from_slice(&header)
}
