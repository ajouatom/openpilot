//! Browser replay, whole-drive summaries and downloads address the same files by kind.
use super::Dashcam;
use carrot_platform::dashcam::{SourceKind, segment_index};
use carrot_protocol::{
    ErrorCode,
    dashcam::{DashcamFile, DashcamFormat, DashcamKind, DashcamSources},
};
use std::fs::File;

fn format(name: &str) -> DashcamFormat {
    match name.rsplit_once('.').map(|(_, ext)| ext) {
        Some("zst") => DashcamFormat::Zstd,
        Some("bz2") => DashcamFormat::Bzip2,
        Some("mp4") => DashcamFormat::Mp4,
        Some("ts") => DashcamFormat::Mpegts,
        Some("hevc") => DashcamFormat::Hevc,
        _ => DashcamFormat::Raw,
    }
}

fn mime(format: DashcamFormat) -> &'static str {
    match format {
        DashcamFormat::Mp4 => "video/mp4",
        DashcamFormat::Mpegts => "video/mp2t",
        DashcamFormat::Hevc => "video/h265",
        DashcamFormat::Zstd | DashcamFormat::Bzip2 | DashcamFormat::Raw => {
            "application/octet-stream"
        }
    }
}

impl Dashcam {
    pub(crate) async fn sources(&self, segment: String) -> Result<DashcamSources, ErrorCode> {
        self.lookup(move |catalog| {
            let index = segment_index(&segment)?;
            let files = catalog
                .sources(&segment)?
                .into_iter()
                .map(|(source, item)| {
                    let kind = match source {
                        SourceKind::Video => DashcamKind::Video,
                        SourceKind::Qlog => DashcamKind::Qlog,
                        SourceKind::Rlog => DashcamKind::Rlog,
                        SourceKind::Front => DashcamKind::Front,
                        SourceKind::Wide => DashcamKind::Wide,
                        SourceKind::Driver => DashcamKind::Driver,
                    };
                    DashcamFile {
                        kind,
                        format: format(item.name),
                        name: item.name.into(),
                        size: item.size,
                    }
                })
                .collect();
            Ok(DashcamSources {
                segment,
                index,
                files,
            })
        })
        .await
    }

    pub(crate) async fn file(
        &self,
        segment: String,
        kind: DashcamKind,
    ) -> Result<(File, &'static str), ErrorCode> {
        self.lookup(move |catalog| {
            let source = catalog.source(
                &segment,
                match kind {
                    DashcamKind::Video => SourceKind::Video,
                    DashcamKind::Rlog => SourceKind::Rlog,
                    DashcamKind::Qlog => SourceKind::Qlog,
                    DashcamKind::Front => SourceKind::Front,
                    DashcamKind::Wide => SourceKind::Wide,
                    DashcamKind::Driver => SourceKind::Driver,
                },
            )?;
            Ok((source.file, mime(format(source.name))))
        })
        .await
    }
}
