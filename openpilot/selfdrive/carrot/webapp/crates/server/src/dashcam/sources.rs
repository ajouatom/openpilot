//! Browser replay, whole-drive summaries and downloads address the same files by kind.
use super::Dashcam;
use carrot_platform::dashcam::{DownloadPlan, SourceKind, segment_index};
use carrot_protocol::{
    ErrorCode,
    dashcam::{
        DashcamDownloadOption, DashcamDownloadPreview, DashcamFile, DashcamFormat, DashcamKind,
        DashcamSources,
    },
};
use std::{collections::HashSet, fs::File};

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

fn kind_of(source: SourceKind) -> DashcamKind {
    match source {
        SourceKind::Video => DashcamKind::Video,
        SourceKind::Qlog => DashcamKind::Qlog,
        SourceKind::Rlog => DashcamKind::Rlog,
        SourceKind::Front => DashcamKind::Front,
        SourceKind::Wide => DashcamKind::Wide,
        SourceKind::Driver => DashcamKind::Driver,
    }
}

impl Dashcam {
    pub(crate) async fn download_plan(
        &self,
        route: String,
        revision: String,
        all: bool,
        ids: Vec<String>,
    ) -> Result<DownloadPlan, ErrorCode> {
        self.lookup(move |catalog| catalog.download(&route, &revision, all, &ids))
            .await
    }

    pub(crate) fn preview_download(plan: DownloadPlan) -> DashcamDownloadPreview {
        let options = SourceKind::ALL
            .into_iter()
            .map(|kind| {
                let mut present = HashSet::new();
                let mut bytes = 0;
                for file in plan.files.iter().filter(|file| file.kind == kind) {
                    present.insert(&file.segment);
                    bytes += file.size;
                }
                let missing = plan
                    .segments
                    .iter()
                    .zip(&plan.indices)
                    .filter_map(|(name, &index)| (!present.contains(name)).then_some(index))
                    .collect();
                DashcamDownloadOption {
                    kind: kind_of(kind),
                    files: present.len(),
                    bytes,
                    missing,
                }
            })
            .collect();
        DashcamDownloadPreview {
            selected: plan.segments.len(),
            stamp: plan.stamp,
            options,
        }
    }

    pub(crate) fn selected_files(
        plan: DownloadPlan,
        stamp: &str,
        kinds: &[DashcamKind],
    ) -> Result<Vec<carrot_platform::dashcam::DownloadFile>, ErrorCode> {
        if plan.stamp != stamp {
            return Err(ErrorCode::Conflict);
        }
        let files: Vec<_> = plan
            .files
            .into_iter()
            .filter(|file| kinds.contains(&kind_of(file.kind)))
            .collect();
        if files.is_empty() {
            return Err(ErrorCode::NotFound);
        }
        Ok(files)
    }

    pub(crate) async fn sources(&self, segment: String) -> Result<DashcamSources, ErrorCode> {
        self.lookup(move |catalog| {
            let index = segment_index(&segment)?;
            let files = catalog
                .sources(&segment)?
                .into_iter()
                .map(|(source, item)| DashcamFile {
                    kind: kind_of(source),
                    format: format(item.name),
                    name: item.name.into(),
                    size: item.size,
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
