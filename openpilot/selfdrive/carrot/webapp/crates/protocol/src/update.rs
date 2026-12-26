//! Checkout operations use named refs and pinned commits. Only explicit
//! remote configuration accepts a transport address.
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum UpdateState {
    Current,
    Available,
    Ahead,
    Diverged,
    Detached,
    NoUpstream,
    Offline,
    /// The available history cannot prove the relationship between the tips.
    Incomplete,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitCommit {
    pub hash: String,
    pub message: String,
    /// ISO 8601 with the committer's offset. Preserve the Git calendar date.
    pub committed_at: String,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitBranch {
    pub name: String,
    pub hash: String,
    /// The remote branch a device branch follows. Absent for remote branches.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub upstream: Option<String>,
}

/// Tracked files that differ from the installed commit. A file with both kinds
/// of change counts once in each. Untracked files never block an update.
#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitWorktree {
    pub staged: u32,
    pub unstaged: u32,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitRemote {
    pub name: String,
    /// Configured fetch address. Omitted from display for private or unsupported URLs.
    pub url: Option<String>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitRemotes {
    /// Opaque revision of the checkout's remote configuration.
    pub revision: String,
    pub remotes: Vec<GitRemote>,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct GitRemoteChange {
    /// Add a missing name or replace the fetch address of an existing one.
    pub name: String,
    pub url: String,
    /// Revision returned when the user reviewed the remote list.
    pub expected: String,
}

#[derive(Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct RemoteBranchRequest {
    /// A configured name from GitRemotes, never an address or a refspec.
    pub name: String,
    /// Revision of the remote list at the time of selection.
    pub expected: String,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct UpdateReport {
    pub state: UpdateState,
    /// Unix seconds of the last explicit check. Absent for local refs only.
    pub checked_at: Option<u64>,
    pub branch: Option<String>,
    pub upstream: Option<String>,
    pub head: String,
    pub version: Option<String>,
    pub target: Option<String>,
    pub target_version: Option<String>,
    /// Exact incoming count when known, independent of the preview length.
    pub pending_count: Option<u32>,
    /// Used by the legacy Git badge only. Keep the v1 wire format unchanged.
    #[serde(skip)]
    pub ahead_count: Option<u32>,
    /// Commits that only exist on this device. Absent when there are none.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub local_commits: Option<u32>,
    /// Why the automatic update did not install this target.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub blocked: Option<GitOutcome>,
    /// The commit before the last change. It can always be restored.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub previous: Option<GitCommit>,
    pub changes: Vec<GitCommit>,
    pub branches: Vec<GitBranch>,
    pub local_branches: Vec<GitBranch>,
    /// Legacy preview. Servers with commit_history return an empty array.
    pub history: Vec<GitCommit>,
    pub shallow: bool,
}

#[derive(Debug, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct HistoryRequest {
    pub head: String,
    pub offset: u32,
    /// Echo next_cursor with next_offset. Omit on the first page and for legacy servers.
    pub cursor: Option<String>,
    pub query: String,
    pub date: String,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct HistoryPage {
    pub commits: Vec<GitCommit>,
    pub next_offset: Option<u32>,
    /// Opaque continuation for this checkout, history depth, filters and offset.
    pub next_cursor: Option<String>,
    pub shallow: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum GitAction {
    Install,
    Recover,
    Cleanup,
    Repair,
    Switch,
    Restore,
    Resume,
}

#[derive(Debug, Deserialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct GitChange {
    pub action: GitAction,
    /// Expected checkout identity at the time of confirmation.
    pub head: String,
    pub branch: Option<String>,
    pub target: String,
    /// Upstream for install/switch, local branch for resume, absent for restore.
    pub name: Option<String>,
    /// The user agreed that local edits and commits are saved, then replaced.
    #[serde(default)]
    pub keep: bool,
    /// One 64-bit identifier, encoded in hex to avoid JS integer rounding.
    pub key: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum GitOutcome {
    Applied,
    Unchanged,
    /// Another Git operation or the device build is running.
    Busy,
    /// Edited files or an unfinished Git operation. Retry with `keep`.
    Dirty,
    /// The selection changed after the user confirmed it.
    Conflict,
    /// Commits that never came from the remote. Retry with `keep`.
    Diverged,
    Offline,
    Incomplete,
    NoSpace,
    Failed,
    Unknown,
}

/// A write to the configured store. A failed write may have reached disk
/// without a successful sync. Unknown includes receipts from older servers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum GitRecord {
    NotRequired,
    Saved,
    Failed,
    Unknown,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
pub struct GitResult {
    /// Checkout result, independent of subsequent writes.
    pub outcome: GitOutcome,
    /// Observed after the operation, including on failure.
    pub head: Option<String>,
    pub branch: Option<String>,
    /// The ref that holds the saved local changes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub kept: Option<String>,
    pub job_id: Option<String>,
    /// Installation timestamp and success flag in git.json.
    pub install_record: GitRecord,
    /// Completion receipt in the configured job store.
    pub job_receipt: GitRecord,
}

impl GitResult {
    pub fn new(outcome: GitOutcome) -> Self {
        Self {
            outcome,
            head: None,
            branch: None,
            kept: None,
            job_id: None,
            install_record: GitRecord::NotRequired,
            job_receipt: GitRecord::Unknown,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case")]
pub enum RebootMode {
    Off,
    Park,
    Disengaged,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(deny_unknown_fields)]
pub struct GitPolicy {
    pub auto_update_git_pull: bool,
    pub auto_update_reboot: RebootMode,
}

/// Compare and replace exactly one field from the last observed policy.
#[derive(Debug, Deserialize, Serialize)]
#[cfg_attr(feature = "openapi", derive(utoipa::ToSchema))]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum GitPolicyPatch {
    AutoUpdateGitPull {
        expected: bool,
        value: bool,
    },
    AutoUpdateReboot {
        expected: RebootMode,
        value: RebootMode,
    },
}
