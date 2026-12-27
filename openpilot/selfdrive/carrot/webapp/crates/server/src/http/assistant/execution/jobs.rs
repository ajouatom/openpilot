//! A queued operation can expire or lose its grant before its worker runs.
use super::{
    Block, Dispatch, Effect, Ledger, Owner, PowerConfirmation, Proposal, Reply, SettingsSource,
    blocked, permissions,
};
use crate::assistant::execution::Commands;

impl Dispatch<'_> {
    pub(super) fn queue(&self, state: &mut Ledger, proposal: Proposal) -> Result<Reply, Block> {
        let (reply, id) = state.submit(
            &self.commands.jobs,
            self.owner,
            self.command,
            self.request_id,
            &proposal,
        )?;
        let source = self.source.clone();
        let owner = self.owner.clone();
        let expires = self.command.expires_at;
        tokio::task::spawn_blocking(move || {
            let commands = source.assistant_commands.as_ref().expect("dispatch host");
            if source
                .start_assistant_job(commands, &owner, &id, expires)
                .is_err()
            {
                let _ = commands.jobs.interrupt(&id);
                return;
            }
            let jobs = &commands.jobs;
            let outcome = match proposal.effect {
                Effect::Backup => {
                    let saved = source
                        .params()
                        .and_then(|params| {
                            crate::settings::backup::save_device(&params, &commands.media)
                        })
                        .is_ok();
                    jobs.finish(&id, u32::from(saved), u32::from(!saved))
                        .map(|_| ())
                        .map_err(|_| Block::StateUnavailable)
                }
                Effect::Power(p) => {
                    match source.apply_power(PowerConfirmation {
                        action: p.action,
                        ticket: p.ticket,
                    }) {
                        Ok(receipt) => commands
                            .lock()
                            .map_err(blocked)
                            .and_then(|mut state| state.finish_cleanup(jobs, &id, receipt)),
                        Err(_) => jobs
                            .finish(&id, 0, p.count)
                            .map(|_| ())
                            .map_err(|_| Block::StateUnavailable),
                    }
                }
                _ => Err(Block::Unsupported),
            };
            if outcome.is_err() {
                let _ = jobs.interrupt(&id);
            }
        });
        Ok(reply)
    }
}

impl SettingsSource {
    pub(super) fn assistant_stationary(&self) -> Result<(), Block> {
        permissions::stationary(
            self.assistant_runtime
                .as_deref()
                .ok_or(Block::StateUnavailable)?,
        )
        .map_err(|_| Block::StateUnavailable)
    }

    fn start_assistant_job(
        &self,
        commands: &Commands,
        owner: &Owner,
        id: &str,
        expires: u64,
    ) -> Result<(), Block> {
        // Serialise the queued-to-running transition with disconnect and grant migration.
        // Long-running I/O after dispatch must not block status requests.
        let state = commands.lock().map_err(blocked)?;
        if !state.tracks(owner, id) {
            return Err(Block::NoJob);
        }
        owner
            .authorize(self.state_root.as_deref().ok_or(Block::StateUnavailable)?)
            .map_err(blocked)?;
        self.assistant_stationary()?;
        if permissions::now_ms().map_err(blocked)? >= expires {
            return Err(Block::Expired);
        }
        commands
            .jobs
            .start_bound(id)
            .map_err(|_| Block::StateUnavailable)?;
        Ok(())
    }
}
