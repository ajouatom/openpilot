//! Only the final review writes Params. A pending marker survives interruption
//! so a partially applied configuration is not mistaken for an existing setup.
mod preset;
mod state;

use super::{audit, backup::restore};
use carrot_platform::{Params, SettingsWriter, StateFiles};
use carrot_protocol::{
    ApplyResult,
    ErrorCode::{self, Conflict, InvalidRequest, Unavailable},
    intro::{IntroRequest, IntroSetup},
};
pub(crate) use state::state;
use std::path::Path;

fn begin(files: &StateFiles) -> Result<(), ErrorCode> {
    state::record(files, "in_progress", false)
}

fn finish(files: &StateFiles, reason: &str) -> Result<(), ErrorCode> {
    state::record(files, reason, true)
}

pub(crate) fn complete(
    files: &StateFiles,
    root: &Path,
    prefix: &str,
    request: IntroRequest,
    observer: Option<&audit::Observer>,
) -> Result<ApplyResult, ErrorCode> {
    let IntroRequest {
        expected_revision,
        setup,
    } = request;
    if expected_revision.is_empty() {
        return Err(InvalidRequest);
    }
    let verify = |params: &Params| {
        if state(files, params)?.revision == expected_revision {
            Ok(())
        } else {
            Err(Conflict)
        }
    };
    match setup {
        IntroSetup::New {
            vehicle,
            preset,
            hda,
        } => preset::apply(
            files,
            root,
            prefix,
            preset::Selection {
                vehicle,
                preset,
                hda,
                expected_revision,
            },
            observer,
        ),
        IntroSetup::Restore { backup } if !backup.keys.is_empty() => restore::apply_guarded(
            files,
            root,
            prefix,
            backup,
            observer,
            |params| {
                verify(params)?;
                begin(files)
            },
            || finish(files, "restored_file"),
        ),
        // A retry after all puts succeeded can have no remaining differences.
        // Confirm the current comparison without replacing the pre-restore copy.
        action => {
            let writer = SettingsWriter::open(root, prefix).map_err(|_| Unavailable)?;
            verify(writer.params())?;
            let reason = if let IntroSetup::Restore { backup } = action {
                let preview = restore::preview(files, writer.params(), &backup.payload)?;
                if preview.revision.as_ref() != Some(&backup.expected_revision) {
                    return Err(Conflict);
                }
                if !preview.changes.is_empty() || preview.same == 0 {
                    return Err(InvalidRequest);
                }
                "restored_file"
            } else {
                "skipped"
            };
            finish(files, reason)?;
            Ok(ApplyResult {
                applied: vec![],
                failed: vec![],
                incomplete: false,
                history_failed: false,
            })
        }
    }
}
