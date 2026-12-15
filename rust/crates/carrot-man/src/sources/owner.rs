use super::{Lifecycle, Snapshot, SourceStore};

fn activation_choice<'a>(values: impl Iterator<Item = &'a Snapshot>) -> Option<Snapshot> {
    values
        .min_by(|a, b| {
            b.activation_epoch
                .cmp(&a.activation_epoch)
                .then(a.source.cmp(&b.source))
        })
        .cloned()
}
fn fallback_choice<'a>(values: impl Iterator<Item = &'a Snapshot>) -> Option<Snapshot> {
    values
        .min_by(|a, b| {
            b.owner_receipt()
                .total_cmp(&a.owner_receipt())
                .then(a.source.cmp(&b.source))
        })
        .cloned()
}

impl SourceStore {
    pub(super) fn select_owner(&mut self, now: f64) -> (Option<Snapshot>, &'static str) {
        // Every snapshot can carry an entire route. Clone only the chosen owner.
        let active = self.snapshots.values().filter(|s| s.fresh(now));
        let current = self.owner.and_then(|o| self.snapshots.get(&o));
        if self.owner.is_none() {
            let selected = activation_choice(active);
            self.owner = selected.as_ref().map(|s| s.source);
            if let Some(selected) = &selected {
                self.owner_epoch_floor = selected.activation_epoch;
                self.owner_seen_activation_revision = self.activation_revision;
            }
            let reason = if selected.is_none() {
                "no_owner"
            } else {
                "activated"
            };
            return (selected, reason);
        }
        if let Some(pending) = self.pending_owner_expiry.take() {
            if let Some(current) =
                current.filter(|c| Some(pending.0) == self.owner && c.session_id == pending.1)
            {
                let alternatives = active.clone().filter(|s| s.source != current.source);
                let selected = fallback_choice(alternatives)
                    .or_else(|| current.fresh(now).then(|| current.clone()));
                self.owner = selected.as_ref().map(|s| s.source);
                self.owner_epoch_floor = if selected.is_none() {
                    0
                } else {
                    active.map(|s| s.activation_epoch).max().unwrap_or(0)
                };
                self.owner_seen_activation_revision = self.activation_revision;
                return (selected, "owner_expired");
            }
        }
        let reason = match current {
            None => "owner_missing",
            Some(current) if current.lifecycle.terminal() => "owner_terminal",
            Some(current) if current.lifecycle != Lifecycle::Guiding => "owner_inactive",
            Some(current) if !current.fresh(now) => "owner_expired",
            Some(current) => {
                let new_activations = active.clone().filter(|s| {
                    self.source_activation_revisions
                        .get(&s.source)
                        .copied()
                        .unwrap_or(0)
                        > self.owner_seen_activation_revision
                });
                if let Some(challenger) = activation_choice(new_activations) {
                    if challenger.activation_epoch > self.owner_epoch_floor
                        || (challenger.activation_epoch == self.owner_epoch_floor
                            && challenger.source < current.source)
                    {
                        self.owner = Some(challenger.source);
                        self.owner_epoch_floor = challenger.activation_epoch;
                        self.owner_seen_activation_revision = self.activation_revision;
                        return (Some(challenger), "new_activation");
                    }
                    self.owner_epoch_floor =
                        self.owner_epoch_floor.max(challenger.activation_epoch);
                    self.owner_seen_activation_revision = self.activation_revision;
                }
                return (Some(current.clone()), "owner_sticky");
            }
        };
        let selected = fallback_choice(active.clone());
        self.owner = selected.as_ref().map(|s| s.source);
        self.owner_epoch_floor = if selected.is_none() {
            0
        } else {
            active.map(|s| s.activation_epoch).max().unwrap_or(0)
        };
        self.owner_seen_activation_revision = self.activation_revision;
        (selected, reason)
    }
}

#[cfg(test)]
mod tests {
    use super::{Lifecycle, Snapshot, SourceStore};
    use crate::sources::{Control, Source};

    fn guidance(source: Source, sequence: u64, now: f64) -> Snapshot {
        Snapshot {
            source,
            session_id: "route".into(),
            sequence,
            received_mono_s: now,
            lifecycle: Lifecycle::Guiding,
            activation_epoch: 0,
            control: Control::default(),
            owner_received_mono_s: None,
            original_json: None,
        }
    }

    #[test]
    fn tie_breaking_sticky_owner_and_fresh_fallback_are_preserved() {
        let mut s = SourceStore::default();
        assert!(s.accept(guidance(Source::CarrotNaviV2, 1, 1.), 1.));
        assert!(s.accept(guidance(Source::TmapLegacy, 1, 1.), 1.));
        let (selected, reason) = s.select_owner(1.);
        assert_eq!(reason, "activated");
        assert_eq!(selected.unwrap().source, Source::TmapLegacy);
        assert!(s.accept(guidance(Source::CarrotNaviV2, 2, 2.), 2.));
        let (selected, reason) = s.select_owner(2.);
        assert_eq!(reason, "owner_sticky");
        assert_eq!(selected.unwrap().source, Source::TmapLegacy);
        let (selected, reason) = s.select_owner(6.);
        assert_eq!(reason, "owner_expired");
        assert_eq!(selected.unwrap().source, Source::CarrotNaviV2);
    }
}
