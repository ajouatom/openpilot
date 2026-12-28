//! Per-host command state. Never persist a relay credential, a proposal, or a raw command.
use super::{Role, grants, setting::Reading};
use crate::jobs::{JobStore, Submission};
use carrot_protocol::{
    ErrorCode::{self, Conflict, Forbidden, Unavailable},
    assistant::{
        execution::{
            AssistantFailure, AssistantLocale, AssistantProgress, AssistantResult as ResultBody,
            AssistantSummary,
        },
        permission::{
            AssistantBlock as Block, AssistantCommand, AssistantPermissionReply as Reply,
        },
    },
    jobs::{JobKind, JobStatus},
    power::{PowerPreview, PowerReceipt},
};
use sha2::{Digest, Sha256};
use std::{
    collections::{BTreeMap, HashMap},
    path::{Path, PathBuf},
    sync::{Mutex, MutexGuard},
    time::{Duration, Instant},
};

const CONFIRM_FOR: Duration = Duration::from_secs(60);
const RETAIN_FOR: Duration = Duration::from_secs(120);
const MAX_RECEIPTS: usize = 1000;

pub(crate) struct Commands {
    pub(crate) media: PathBuf,
    pub(crate) jobs: JobStore,
    pub(crate) device: Option<super::device::Device>,
    ledger: Mutex<Ledger>,
}

impl Commands {
    pub(crate) fn new(media: PathBuf, jobs: JobStore, repository: Option<PathBuf>) -> Self {
        Self {
            media,
            jobs,
            device: repository.map(super::device::Device::new),
            ledger: Mutex::default(),
        }
    }

    pub(crate) fn lock(&self) -> Result<MutexGuard<'_, Ledger>, ErrorCode> {
        self.ledger.lock().map_err(|_| Unavailable)
    }
}

#[derive(Clone, PartialEq, Eq, Hash)]
pub(crate) struct Owner {
    role: Role,
    origin: String,
    digest: String,
}

impl Owner {
    fn new(role: Role, origin: &str, token: &str) -> Self {
        Self {
            role,
            origin: origin.to_owned(),
            digest: grants::digest(token),
        }
    }

    pub(crate) fn authorize(&self, root: &Path) -> Result<(), ErrorCode> {
        if grants::bound(root, &self.origin, self.role, &self.digest)? {
            Ok(())
        } else {
            Err(Forbidden)
        }
    }
}

pub(crate) enum Effect {
    Setting(Reading),
    Recording(bool),
    Power(PowerPreview),
    Backup,
}

pub(crate) struct Proposal {
    id: String,
    created: Instant,
    pub(crate) action: String,
    pub(crate) effect: Effect,
}

struct Cached {
    command: AssistantCommand,
    locale: AssistantLocale,
    reply: Reply,
    created: Instant,
}

struct Tracked {
    id: String,
    action: String,
    progress: Option<AssistantProgress>,
}

#[derive(Default)]
pub(crate) struct Ledger {
    pending: HashMap<Owner, Proposal>,
    receipts: HashMap<(Owner, String), Cached>,
    tracked: HashMap<(Owner, String), Tracked>,
}

pub(crate) fn result(result: ResultBody) -> Reply {
    Reply::Result {
        result,
        progress: None,
        history_failed: None,
    }
}

impl Ledger {
    pub(crate) fn disable(&mut self, origin: &str, role: Role, token: &str) {
        let owner = Owner::new(role, origin, token);
        self.pending.remove(&owner);
        self.tracked.retain(|(who, _), _| who != &owner);
    }

    pub(crate) fn forget(&mut self, origin: &str, credentials: &BTreeMap<String, String>) {
        if let Ok(roles) = grants::named_credentials(credentials) {
            for (role, token) in roles {
                self.disable(origin, role, token);
            }
        }
    }

    // Caller holds the same mutex for grant changes and for dispatch. A retry
    // may only see its own original receipt, never another owner's proposal.
    pub(crate) fn dispatch(
        &mut self,
        root: &Path,
        origin: &str,
        role: Role,
        request: (String, AssistantCommand, AssistantLocale),
        apply: impl FnOnce(&mut Self, &Owner, &AssistantCommand) -> Result<Reply, ErrorCode>,
    ) -> Result<Reply, ErrorCode> {
        let (token, command, locale) = request;
        if !super::valid_token(&token) || !super::valid_token(&command.id) {
            return Err(ErrorCode::InvalidRequest);
        }
        let owner = Owner::new(role, origin, &token);
        owner.authorize(root)?;
        self.pending
            .retain(|_, p| p.created.elapsed() < CONFIRM_FOR);
        self.receipts
            .retain(|_, r| r.created.elapsed() < RETAIN_FOR);
        let key = (owner.clone(), command.id.clone());
        if let Some(cached) = self.receipts.get(&key) {
            return if cached.command == command && cached.locale == locale {
                Ok(cached.reply.clone())
            } else {
                Err(Conflict)
            };
        }
        if self.receipts.len() >= MAX_RECEIPTS {
            return Err(Unavailable);
        }
        let reply = apply(self, &owner, &command)?;
        self.receipts.insert(
            key,
            Cached {
                command,
                locale,
                reply: reply.clone(),
                created: Instant::now(),
            },
        );
        Ok(reply)
    }

    pub(crate) fn prepare(
        &mut self,
        owner: &Owner,
        effect: Effect,
        summary: AssistantSummary,
    ) -> Result<Reply, Block> {
        let action = match &summary {
            AssistantSummary::Tool { action, .. } => action.clone(),
            AssistantSummary::Setting { .. } => String::new(),
        };
        let id = grants::random_id().map_err(|_| Block::StateUnavailable)?;
        self.pending.insert(
            owner.clone(),
            Proposal {
                id: id.clone(),
                created: Instant::now(),
                action,
                effect,
            },
        );
        Ok(result(ResultBody::Prepared {
            proposal_id: id,
            expires_in_seconds: CONFIRM_FOR.as_secs() as u32,
            confirmation_required: true,
            summary,
        }))
    }

    pub(crate) fn cancel(&mut self, owner: &Owner) {
        self.pending.remove(owner);
    }

    pub(crate) fn take(&mut self, owner: &Owner, id: &str) -> Result<Proposal, Block> {
        if self.pending.get(owner).is_none_or(|p| p.id != id) {
            return Err(Block::NoProposal);
        }
        self.pending
            .remove(owner)
            .filter(|p| p.created.elapsed() < CONFIRM_FOR)
            .ok_or(Block::NoProposal)
    }

    pub(crate) fn submit(
        &mut self,
        jobs: &JobStore,
        owner: &Owner,
        command: &AssistantCommand,
        request_id: u64,
        proposal: &Proposal,
    ) -> Result<(Reply, String), Block> {
        let total = match &proposal.effect {
            Effect::Backup => 1,
            Effect::Power(p) => p.count,
            _ => return Err(Block::Unsupported),
        };
        let identity: [u8; 32] = Sha256::new()
            .chain_update(b"assistant-tools")
            .chain_update(&owner.digest)
            .chain_update(&command.id)
            .finalize()
            .into();
        let key = u64::from_be_bytes(identity[..8].try_into().unwrap());
        let submitted = jobs
            .submit_bound(
                Submission {
                    request_id,
                    key,
                    kind: JobKind::AssistantTools,
                    total,
                    cancelable: false,
                },
                identity,
            )
            .map_err(|_| Block::StateUnavailable)?;
        if !submitted.created {
            return Err(Block::StateChanged);
        }
        let id = submitted.job.job_id;
        // The relay accepts exactly 12 hex digits. Keep the full JobStore ID internally.
        self.tracked.retain(|_, t| jobs.get(&t.id).is_ok());
        let job_id = id.trim_start_matches("job-")[..12].to_owned();
        let slot = (owner.clone(), job_id.clone());
        if self.tracked.contains_key(&slot) {
            let _ = jobs.interrupt(&id);
            return Err(Block::StateUnavailable);
        }
        let action = proposal.action.clone();
        self.tracked.insert(
            slot,
            Tracked {
                id: id.clone(),
                action: action.clone(),
                progress: None,
            },
        );
        Ok((result(ResultBody::Running { action, job_id }), id))
    }

    pub(crate) fn tracks(&self, owner: &Owner, id: &str) -> bool {
        self.tracked
            .iter()
            .any(|((who, _), job)| who == owner && job.id == id)
    }

    pub(crate) fn finish_cleanup(
        &mut self,
        jobs: &JobStore,
        id: &str,
        receipt: PowerReceipt,
    ) -> Result<(), Block> {
        let progress = AssistantProgress {
            count: receipt.count,
            applied: receipt.applied,
            skipped: receipt.skipped,
        };
        let failed = receipt
            .count
            .checked_sub(receipt.applied)
            .ok_or(Block::StateUnavailable)?;
        jobs.finish(id, receipt.applied, failed)
            .map_err(|_| Block::StateUnavailable)?;
        if let Some(t) = self.tracked.values_mut().find(|t| t.id == id) {
            t.progress = Some(progress);
        }
        Ok(())
    }

    pub(crate) fn status(
        &self,
        jobs: &JobStore,
        owner: &Owner,
        job_id: String,
    ) -> Result<Reply, Block> {
        let t = self
            .tracked
            .get(&(owner.clone(), job_id.clone()))
            .ok_or(Block::NoJob)?;
        let job = jobs.get(&t.id).map_err(|_| Block::NoJob)?;
        let action = t.action.clone();
        let result = match job.status {
            JobStatus::Succeeded => ResultBody::Completed { action, job_id },
            JobStatus::Failed => ResultBody::Failed {
                error: AssistantFailure::JobFailed,
            },
            JobStatus::PartialFailure => ResultBody::Failed {
                error: AssistantFailure::PartialFailure,
            },
            JobStatus::Interrupted | JobStatus::Canceled => ResultBody::Unknown { action, job_id },
            _ => ResultBody::Running { action, job_id },
        };
        Ok(Reply::Result {
            result,
            progress: t.progress.clone(),
            history_failed: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use carrot_protocol::{assistant::permission::AssistantIntent, power::PowerAction};

    fn deletion() -> Proposal {
        Proposal {
            id: grants::random_id().unwrap(),
            created: Instant::now(),
            action: "delete_all_logs".into(),
            effect: Effect::Power(PowerPreview {
                action: PowerAction::DeleteLogs,
                ticket: String::new(),
                count: 3,
                skipped: 1,
            }),
        }
    }

    #[test]
    fn expiry_and_address_changes_only_discard_matching_proposals() {
        let mut state = Ledger::default();
        let token = grants::random_id().unwrap();
        let owner = Owner::new(Role::Tools, "old", &token);
        let other = Owner::new(Role::Tools, "old", &grants::random_id().unwrap());
        let mut expired = deletion();
        expired.created -= CONFIRM_FOR;
        let id = expired.id.clone();
        state.pending.insert(owner.clone(), expired);
        assert!(matches!(state.take(&owner, &id), Err(Block::NoProposal)));
        state.pending.insert(owner.clone(), deletion());
        state.pending.insert(other.clone(), deletion());
        state.tracked.insert(
            (owner.clone(), "alias".into()),
            Tracked {
                id: "queued".into(),
                action: "backup_settings".into(),
                progress: None,
            },
        );
        let credentials = BTreeMap::from([("tools".into(), token)]);
        state.forget("new", &credentials);
        assert_eq!(state.pending.len(), 2);
        assert!(state.tracks(&owner, "queued"));
        state.forget("old", &credentials);
        assert!(!state.tracks(&owner, "queued"));
        assert!(!state.pending.contains_key(&owner));
        assert!(state.pending.contains_key(&other));
    }

    #[test]
    fn partial_cleanup_is_not_success_and_status_is_owner_scoped() {
        let mut state = Ledger::default();
        let jobs = JobStore::memory();
        let owner = Owner::new(Role::Tools, "local", &grants::random_id().unwrap());
        let proposal = deletion();
        let command = AssistantCommand {
            id: grants::random_id().unwrap(),
            expires_at: crate::assistant::permissions::now_ms().unwrap() + 30_000,
            intent: AssistantIntent::Commit {
                proposal_id: proposal.id.clone(),
            },
        };
        let (reply, id) = state.submit(&jobs, &owner, &command, 1, &proposal).unwrap();
        let Reply::Result {
            result: ResultBody::Running { job_id, .. },
            ..
        } = reply
        else {
            panic!()
        };
        let other = Owner::new(Role::Tools, "local", &grants::random_id().unwrap());
        assert_eq!(
            state.status(&jobs, &other, job_id.clone()),
            Err(Block::NoJob)
        );
        jobs.start_bound(&id).unwrap();
        state
            .finish_cleanup(
                &jobs,
                &id,
                PowerReceipt {
                    action: PowerAction::DeleteLogs,
                    count: 3,
                    applied: 2,
                    skipped: 1,
                    requested: false,
                },
            )
            .unwrap();
        assert_eq!(jobs.get(&id).unwrap().status, JobStatus::PartialFailure);
        assert_eq!(
            state.status(&jobs, &owner, job_id).unwrap(),
            Reply::Result {
                result: ResultBody::Failed {
                    error: AssistantFailure::PartialFailure
                },
                progress: Some(AssistantProgress {
                    count: 3,
                    applied: 2,
                    skipped: 1
                }),
                history_failed: None,
            }
        );
    }
}
