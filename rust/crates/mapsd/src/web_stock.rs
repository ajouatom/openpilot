//! Shared stock display producer. Vector tiles and PNG work run off the model loop.
mod diagnostics;
mod follow;
use super::{monotonic, store_root, Source};
use openpilot_mapsd::{
    display::{RouteFrame, TurnNotice, DEFAULT_VIEW_METERS},
    preview::{self, STOCK_WEB_PATH},
    renderer::{LocationMarker, MapRenderer, Position, SIZE},
    stock_display::{MergeNotice, Motion, Preview, StockDisplay, TurnCandidate},
    stock_route::DisplayRequest,
    tiles::HybridTiles,
};
use std::{
    path::Path,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex, Weak,
    },
    time::Duration,
};

const FRAME_LIFETIME: f64 = 2.;
const WAIT_LABEL: &str = "WAITING FOR ROUTE";

#[derive(Clone, Copy, PartialEq)]
pub struct Guidance {
    pub candidate: TurnCandidate,
    pub notice: TurnNotice,
    pub last_seen: u64,
    pub connectable: bool,
}

#[derive(Clone, Copy, Default, PartialEq)]
pub enum Target {
    #[default]
    Off,
    Status {
        epoch: u64,
        reason: &'static str,
    },
    Area {
        epoch: u64,
        pose: Position,
        view: f64,
        marker: LocationMarker,
        awaiting_route: bool,
    },
    Hold {
        epoch: u64,
        motion: Motion,
        turn: Option<Guidance>,
        view: f64,
        continuity_lost: bool,
    },
    Active {
        merge: Option<MergeNotice>,
        epoch: u64,
        motion: Motion,
        turn: Option<Guidance>,
        view: f64,
        horizon: f64,
        continuity_lost: bool,
        selection_expired: bool,
    },
}

impl Target {
    fn epoch(self) -> u64 {
        match self {
            Self::Off => 0,
            Self::Status { epoch, .. }
            | Self::Area { epoch, .. }
            | Self::Hold { epoch, .. }
            | Self::Active { epoch, .. } => epoch,
        }
    }

    fn turn(self) -> Option<Guidance> {
        match self {
            Self::Active { turn, .. } | Self::Hold { turn, .. } => turn,
            _ => None,
        }
    }

    pub(super) fn pose(self) -> Option<Position> {
        match self {
            Self::Area { pose, .. } => Some(pose),
            Self::Active { motion, .. } | Self::Hold { motion, .. } => Some(motion.pose),
            _ => None,
        }
    }

    fn key(self) -> (u64, &'static str, Option<(u64, u8, bool, bool)>) {
        let status = match self {
            Self::Area {
                marker: LocationMarker::Last,
                ..
            } => "last",
            Self::Area {
                marker: LocationMarker::Arrow,
                ..
            } => "heading",
            Self::Area { .. } => "location",
            Self::Active {
                selection_expired: true,
                ..
            } => "expired",
            Self::Active { .. } | Self::Hold { .. } => "active",
            _ => self.reason(),
        };
        (
            self.epoch(),
            status,
            self.turn().map(|turn| {
                (
                    turn.candidate.stamp,
                    turn.notice.side,
                    turn.notice.city,
                    turn.connectable,
                )
            }),
        )
    }

    fn continuity_lost(self) -> bool {
        match self {
            Self::Active {
                continuity_lost, ..
            }
            | Self::Hold {
                continuity_lost, ..
            } => continuity_lost,
            _ => false,
        }
    }

    fn selection_expired(self) -> bool {
        matches!(
            self,
            Self::Active {
                selection_expired: true,
                ..
            }
        )
    }

    fn awaiting_route(self) -> bool {
        self.selection_expired()
            || matches!(
                self,
                Self::Area {
                    awaiting_route: true,
                    ..
                }
            )
    }

    fn view(self) -> f64 {
        match self {
            Self::Active { view, .. } | Self::Hold { view, .. } | Self::Area { view, .. } => view,
            _ => DEFAULT_VIEW_METERS,
        }
    }

    fn reason(self) -> &'static str {
        match self {
            Self::Off => "",
            Self::Status { reason, .. } => reason,
            Self::Hold { .. } | Self::Area { .. } => "position",
            Self::Active { .. } => "route_match",
        }
    }

    fn active(self) -> bool {
        matches!(
            self,
            Self::Hold { .. } | Self::Active { .. } | Self::Area { .. }
        )
    }
}

#[derive(Default)]
struct Request {
    target: Target,
    generation: u64,
    lifetime: u64,
    revision: u64,
    updated: f64,
    remote: (u64, Option<Source>),
    panel: bool,
    web: bool,
    published: Option<(&'static str, f64)>,
    frame: Option<RouteFrame>,
    location: Option<(Position, f64)>,
    hold_redraw: bool,
    png: Vec<u8>,
}

impl Request {
    fn invalidate(&mut self) {
        self.generation += 1;
        self.revision += 1;
        self.published = None;
        self.frame = None;
        self.location = None;
        self.hold_redraw = false;
        self.png.clear();
    }

    fn set_target(&mut self, target: Target, panel: bool, web: bool, now: f64) {
        let web = web && target != Target::Off;
        // A stationary position can extend a route, never old ramp evidence.
        let expired_phase = matches!(target, Target::Hold { .. })
            && self
                .frame
                .as_ref()
                .is_some_and(|f| f.turn.is_some_and(|t| t.phase.is_some()) && now >= f.valid_until);
        let jumped = self
            .target
            .turn()
            .zip(target.turn())
            .is_some_and(|(old, new)| (old.notice.distance - new.notice.distance).abs() > 25.);
        // A brief position dropout invalidates the PNG, but keep the
        // same-epoch passed-turn and deviation guards for recovery.
        if self.target.epoch() != target.epoch()
            || (self.target.selection_expired() && !target.selection_expired())
            || (target.selection_expired() && !matches!(self.target, Target::Active { .. }))
            || (self.target.reason() != target.reason()
                && matches!(
                    target,
                    Target::Off
                        | Target::Status {
                            reason: "route" | "route_recalculating",
                            ..
                        }
                ))
        {
            self.lifetime += 1;
        }
        if expired_phase
            || self.target.key() != target.key()
            || self.target.awaiting_route() != target.awaiting_route()
            || self.target.continuity_lost() != target.continuity_lost()
            || jumped
        {
            self.invalidate();
        } else if matches!(self.target, Target::Hold { .. })
            != matches!(target, Target::Hold { .. })
        {
            // Keep the last frame at a stop, but reject work from before it.
            self.generation += 1;
            if matches!(target, Target::Hold { .. }) {
                if let Some((still, _, _)) = preview::follow_layers(&self.png) {
                    self.png.truncate(still.len());
                    self.published = None;
                }
            }
        }
        if matches!(target, Target::Hold { .. })
            && self.target.turn().zip(target.turn()).is_some_and(|(a, b)| {
                (a.notice.distance / 10.).ceil() != (b.notice.distance / 10.).ceil()
            })
        {
            // Keep the previous still available until the worker has rendered
            // the next distance label for this same turn.
            self.hold_redraw = true;
            self.generation += 1;
        }
        if self.web != web {
            self.published = None;
        }
        self.target = target;
        self.panel = panel;
        self.web = web;
        self.updated = now;
    }

    fn set_source(&mut self, source: Option<Source>) {
        self.invalidate();
        self.remote = (self.remote.0 + 1, source);
        self.lifetime += 1;
    }

    fn accepts(&self, generation: u64, started: f64, now: f64) -> bool {
        self.generation == generation
            && matches!(self.target, Target::Active { .. })
            && now - self.updated < 1.
            && now - started < 0.5
    }

    fn set_location(
        &mut self,
        generation: u64,
        started: f64,
        now: f64,
        pose: Position,
        png: Vec<u8>,
    ) -> bool {
        if !self.web
            || self.generation != generation
            || now - self.updated >= 1.
            || now - started >= 0.5
            || !matches!(self.target, Target::Area { pose: current, marker, .. }
                if marker == LocationMarker::Arrow || current == pose)
        {
            return false;
        }
        self.location = Some((pose, now));
        self.png = png;
        true
    }

    fn visible_frame(&self, now: f64) -> Option<&RouteFrame> {
        self.frame.as_ref().filter(|frame| {
            now < frame.valid_until
                || (matches!(self.target, Target::Hold { .. })
                    && frame.turn.is_none_or(|t| t.phase.is_none()))
        })
    }

    fn held_notice(&self, now: f64) -> Option<TurnNotice> {
        let latest = self.target.turn().map(|turn| turn.notice);
        let Some(frame) = self.visible_frame(now) else {
            return latest;
        };
        match (frame.turn, latest) {
            (Some(old), Some(current))
                if old.phase.is_none() && frame.status != "route_position" =>
            {
                Some(TurnNotice {
                    confirmed: old.confirmed,
                    ..current
                })
            }
            _ => frame.turn,
        }
    }

    fn frame_for(&self, now: f64) -> RouteFrame {
        let mut frame = self
            .visible_frame(now)
            .cloned()
            .unwrap_or_else(|| RouteFrame {
                camera: None,
                epoch: self.target.epoch(),
                revision: self.revision,
                observed_at: self.updated,
                valid_until: now + FRAME_LIFETIME,
                view_meters: self.target.view(),
                status: self.target.reason().into(),
                turn: self.target.turn().map(|turn| turn.notice),
                points: Vec::new(),
            });
        frame.camera = self
            .target
            .pose()
            .map(|p| [p.longitude, p.latitude, p.bearing]);
        if let Target::Area { marker, .. } = self.target {
            frame.status = if marker == LocationMarker::Last {
                "last_fix"
            } else {
                "location"
            }
            .into();
            frame.valid_until = now + 1.;
        }
        if self.target.awaiting_route() {
            frame.status = "route_wait".into();
            frame.turn = None;
        }
        if matches!(self.target, Target::Hold { .. }) {
            if frame.turn.is_none_or(|notice| notice.phase.is_none()) {
                frame.valid_until = now + FRAME_LIFETIME;
            }
            frame.turn = self.held_notice(now);
        }
        frame
    }

    fn reason(&self, now: f64) -> &'static str {
        if !self.web {
            return "";
        }
        if matches!(self.target, Target::Area { .. }) {
            return match self.location {
                Some((_, at)) if now - at < FRAME_LIFETIME && !self.png.is_empty() => "ready",
                Some(_) => "tiles",
                None => "position",
            };
        }
        match self.visible_frame(now).map(|frame| frame.status.as_str()) {
            Some("route_position") => "route_position",
            Some(_) if !self.png.is_empty() => "ready",
            Some("tiles") => "tiles",
            _ => self.target.reason(),
        }
    }

    fn publish(&mut self, now: f64, changed: bool) {
        let reason = self.reason(now);
        if !changed
            && self
                .published
                .is_some_and(|(old, at)| old == reason && (reason.is_empty() || now - at < 1.))
        {
            return;
        }
        let result = if reason.is_empty() {
            match std::fs::remove_file(STOCK_WEB_PATH) {
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(()),
                result => result,
            }
        } else {
            let png = if reason == "ready" {
                &self.png[..]
            } else {
                &[]
            };
            preview::write_stock_web(Path::new(STOCK_WEB_PATH), reason, png)
        };
        match result {
            Ok(()) => self.published = Some((reason, now)),
            Err(error) => eprintln!("mapsd: write stock web preview: {error}"),
        }
    }
}

#[derive(Default)]
pub struct WebStock {
    shared: Arc<Mutex<Request>>,
    running: bool,
    retry_at: f64,
}

impl WebStock {
    pub fn update(
        &mut self,
        target: Target,
        panel: bool,
        web: bool,
        now: f64,
        source: impl FnOnce() -> Option<Source>,
        stop: &Arc<AtomicBool>,
    ) {
        if let Ok(mut request) = self.shared.lock() {
            request.set_target(target, panel, web, now);
            request.publish(now, false);
        }
        if target.active() && (panel || web) && !self.running && now >= self.retry_at {
            let worker = Arc::downgrade(&self.shared);
            let stop = Arc::clone(stop);
            if let Ok(mut request) = self.shared.lock() {
                request.set_source(source());
            }
            match std::thread::Builder::new()
                .name("mapsd-stock-display".into())
                .spawn(move || run(&worker, &stop))
            {
                Ok(_) => self.running = true,
                Err(error) => {
                    eprintln!("mapsd: start stock display: {error}");
                    self.retry_at = now + 5.;
                }
            }
        }
    }

    pub fn set_source(&self, source: impl FnOnce() -> Option<Source>) {
        if self.running {
            if let Ok(mut request) = self.shared.lock() {
                request.set_source(source());
            }
        }
    }

    pub fn panel_frame(&self, now: f64) -> Option<RouteFrame> {
        let request = self.shared.lock().ok()?;
        if !request.panel || matches!(request.target, Target::Off) {
            return None;
        }
        Some(request.frame_for(now))
    }
}

fn run(shared: &Weak<Mutex<Request>>, stop: &AtomicBool) {
    let mut diagnostics = diagnostics::TurnLog::default();
    let mut logger = openpilot_logging::producer::Factory::for_runtime()
        .ok()
        .map(|factory| factory.logger());
    let mut remote_revision = None;
    let mut current_lifetime = None;
    let mut tiles = None;
    let mut renderer = MapRenderer::default();
    let mut display = StockDisplay::default();
    let mut backdrop = None;
    while !stop.load(Ordering::Relaxed) {
        let started = monotonic();
        let (target, generation, lifetime, source, web, cached, hold, held_notice) = {
            let Some(shared) = shared.upgrade() else {
                return;
            };
            let Ok(mut request) = shared.lock() else {
                return;
            };
            let demanded = (request.panel || request.web) && started - request.updated < 1.;
            let target = if demanded {
                request.target
            } else {
                Target::Off
            };
            let source = if target.active() && remote_revision != Some(request.remote.0) {
                remote_revision = Some(request.remote.0);
                Some(request.remote.1.take())
            } else {
                None
            };
            let hold = match target {
                Target::Hold { motion, .. }
                    if request.web
                        && (request.hold_redraw
                            || request.png.is_empty()
                            || motion.speed >= 0.1) =>
                {
                    Some(request.frame_for(started))
                }
                _ => None,
            };
            // Refresh an unchanged locator once a second. Missing tiles,
            // a new position or a new heading get the full worker cadence.
            let cached = matches!(target, Target::Area { pose, .. }
                if !request.png.is_empty() && request.location.is_some_and(|(old, at)|
                    old == pose && started - at < 1.));
            (
                target,
                request.generation,
                request.lifetime,
                source,
                request.web,
                cached,
                hold,
                matches!(target, Target::Hold { .. })
                    .then(|| request.held_notice(started))
                    .flatten(),
            )
        };
        if !matches!(target, Target::Active { .. }) {
            diagnostics.observe(started, target, held_notice, "hold", None, logger.as_mut());
        }
        if current_lifetime != Some(lifetime) {
            current_lifetime = Some(lifetime);
            display = StockDisplay::default();
            backdrop = None;
        }
        if !web
            || !matches!(
                target,
                Target::Active { .. }
                    | Target::Hold { .. }
                    | Target::Area {
                        marker: LocationMarker::Arrow,
                        ..
                    }
            )
        {
            backdrop = None;
        }
        if let Some(source) = source {
            renderer = MapRenderer::default();
            tiles = HybridTiles::new_web(&store_root(), source, Box::new(monotonic))
                .map_err(|error| eprintln!("mapsd: open stock display tile cache: {error}"))
                .ok();
        }

        if let Some(tiles) = tiles.as_mut() {
            tiles.begin_display_frame();
        }
        if let Target::Active {
            merge,
            epoch,
            motion,
            turn,
            view,
            horizon,
            continuity_lost,
            selection_expired,
        } = target
        {
            let mut next_display = display.clone();
            let candidate = turn.map(|turn| turn.candidate);
            let query = DisplayRequest {
                horizon,
                turn: candidate.map(|turn| turn.exit),
                connectable: turn.is_some_and(|turn| turn.connectable),
                stop_at_junction: continuity_lost,
            };
            next_display.set_merge(merge);
            let match_path = |pose, query| {
                let tiles = tiles.as_mut().ok_or_else(|| {
                    openpilot_mapsd::Error::Remote("stock display cache unavailable".into())
                })?;
                renderer.stock_guidance_match(tiles, pose, query)
            };
            let (status, points) = if selection_expired {
                let points = next_display.expired_approach(epoch, started, motion, match_path);
                (
                    if points.is_empty() {
                        "location"
                    } else {
                        "ready"
                    },
                    points,
                )
            } else {
                let result = next_display.update_guidance_with_match(
                    epoch,
                    started,
                    motion,
                    candidate,
                    turn.map_or(0, |turn| turn.last_seen),
                    query,
                    match_path,
                );
                match result {
                    Ok(Preview::Path(points)) => ("ready", points.to_vec()),
                    Ok(Preview::Deviated) => ("route_position", Vec::new()),
                    Ok(Preview::NoMatch) => ("route_match", Vec::new()),
                    Err(_) => ("tiles", Vec::new()),
                }
            };
            let turn = turn
                .filter(|turn| status != "route_position" && next_display.show_turn(turn.candidate))
                .map(|turn| TurnNotice {
                    confirmed: next_display.connected(),
                    ..turn.notice
                });
            let turn = if status == "ready" {
                next_display.ramp_notice().or(turn)
            } else {
                turn
            };
            let valid_until = match (turn.and_then(|t| t.phase), merge) {
                (Some(openpilot_mapsd::display::RampPhase::Merge), Some(evidence)) => {
                    (evidence.observed_at as f64 / 1e9 + FRAME_LIFETIME)
                        .min(started + FRAME_LIFETIME)
                }
                _ => started + FRAME_LIFETIME,
            };
            let label = turn.map(TurnNotice::label);
            let label = if selection_expired {
                Some(WAIT_LABEL)
            } else {
                label.as_deref()
            };
            let png = if web && status != "route_position" {
                draw(&mut renderer, tiles.as_mut(), motion, view, &points, label)
            } else {
                Vec::new()
            };
            let png = if !png.is_empty() {
                follow::pack(
                    &mut backdrop,
                    &mut renderer,
                    motion.pose,
                    view,
                    &points,
                    label,
                    next_display.match_failure().map(|f| f.reason()),
                    lifetime,
                    started,
                    valid_until,
                    png,
                )
            } else {
                png
            };
            let Some(shared) = shared.upgrade() else {
                return;
            };
            let Ok(mut request) = shared.lock() else {
                return;
            };
            let now = monotonic();
            if request.accepts(generation, started, now) && now < valid_until {
                display = next_display;
                request.revision += 1;
                request.frame = Some(RouteFrame {
                    camera: None,
                    epoch,
                    revision: request.revision,
                    observed_at: started,
                    valid_until,
                    view_meters: view,
                    status: status.into(),
                    turn,
                    points,
                });
                request.png = png;
                if request.web {
                    request.publish(now, true);
                }
                // Only diagnose accepted frames, and never log under the display lock.
                drop(request);
                diagnostics.observe(
                    now,
                    target,
                    turn,
                    status,
                    display.match_failure(),
                    logger.as_mut(),
                );
            }
        } else if let Target::Area {
            pose, view, marker, ..
        } = target
        {
            if web && !cached {
                let label = target.awaiting_route().then_some(WAIT_LABEL);
                let png = location(&mut renderer, tiles.as_mut(), pose, view, marker, label);
                let png = if marker == LocationMarker::Arrow && !png.is_empty() {
                    follow::pack(
                        &mut backdrop,
                        &mut renderer,
                        pose,
                        view,
                        &[],
                        label,
                        None,
                        lifetime,
                        started,
                        started + FRAME_LIFETIME,
                        png,
                    )
                } else {
                    png
                };
                if let Some(shared) = shared.upgrade() {
                    if let Ok(mut request) = shared.lock() {
                        let now = monotonic();
                        if request.set_location(generation, started, now, pose, png) {
                            request.publish(now, true);
                        }
                    }
                }
            }
        } else if let (Target::Hold { motion, .. }, Some(frame)) = (target, hold) {
            let png = draw(
                &mut renderer,
                tiles.as_mut(),
                motion,
                frame.view_meters,
                &frame.points,
                frame.turn.map(TurnNotice::label).as_deref(),
            );
            if let Some(shared) = shared.upgrade() {
                if let Ok(mut request) = shared.lock() {
                    let now = monotonic();
                    if request.web
                        && request.generation == generation
                        && matches!(request.target, Target::Hold { .. })
                        && now - request.updated < 1.
                        && now < frame.valid_until
                        && !png.is_empty()
                    {
                        // A redraw never extends the observation time of a merge.
                        request.hold_redraw = false;
                        request.frame = Some(frame);
                        request.png = png;
                        request.publish(now, true);
                    }
                }
            }
        } else if matches!(
            target,
            Target::Off
                | Target::Status {
                    reason: "route" | "route_recalculating",
                    ..
                }
        ) {
            display = StockDisplay::default();
        }
        std::thread::sleep(Duration::from_millis(250));
    }
}

fn location(
    renderer: &mut MapRenderer,
    tiles: Option<&mut HybridTiles<Source>>,
    pose: Position,
    view: f64,
    marker: LocationMarker,
    label: Option<&str>,
) -> Vec<u8> {
    let Some(mut image) = tiles.and_then(|tiles| {
        renderer
            .render_location(tiles, pose, view, marker)
            .ok()
            .flatten()
    }) else {
        return Vec::new();
    };
    if marker == LocationMarker::Last {
        preview::draw_turn_label(&mut image, SIZE, "LAST FIX");
    }
    encode_notice(image, label)
}

fn draw(
    renderer: &mut MapRenderer,
    tiles: Option<&mut HybridTiles<Source>>,
    motion: Motion,
    view: f64,
    points: &[[f64; 2]],
    label: Option<&str>,
) -> Vec<u8> {
    if points.is_empty() && label.is_none() {
        return location(
            renderer,
            tiles,
            motion.pose,
            view,
            LocationMarker::Arrow,
            None,
        );
    }
    let image = match tiles.and_then(|tiles| {
        renderer
            .render_guidance(tiles, motion.pose, points, view)
            .ok()
    }) {
        Some(result) if result.valid_display() || (points.is_empty() && label.is_some()) => {
            result.image
        }
        _ if points.is_empty() && label.is_some() => vec![0; SIZE * SIZE],
        _ => return Vec::new(),
    };
    encode_notice(image, label)
}

fn encode_notice(mut image: Vec<u8>, label: Option<&str>) -> Vec<u8> {
    if let Some(label) = label {
        preview::draw_turn_label(&mut image, SIZE, label);
    }
    preview::encode_gray(&image, SIZE as u32, SIZE as u32).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_mapsd::{renderer::Position, stock_route::Exit};

    #[test]
    fn expired_selection_and_recalculation_discard_inflight_turn_and_preserve_heading() {
        let mut request = Request::default();
        let pose = Position {
            latitude: 37.,
            longitude: 127.,
            bearing: 95.,
        };
        let active = |epoch| Target::Active {
            epoch,
            merge: None,
            turn: None,
            view: 300.,
            motion: Motion { pose, speed: 10. },
            horizon: 500.,
            continuity_lost: false,
            selection_expired: false,
        };
        request.set_target(active(5), true, true, 1.);
        let old = request.generation;
        let mut frame = request.frame_for(1.);
        frame.turn = Some(TurnNotice {
            side: 1,
            distance: 100.,
            city: true,
            confirmed: true,
            phase: None,
        });
        frame.points = vec![[127., 37.], [127., 37.001]];
        request.frame = Some(frame);
        request.png = vec![1, 2, 3];
        let locator = |awaiting_route| Target::Area {
            epoch: 0,
            pose,
            view: 300.,
            marker: LocationMarker::Arrow,
            awaiting_route,
        };
        request.set_target(locator(true), true, true, 1.05);
        let waiting = request.frame_for(1.05);
        assert_eq!(waiting.status, "route_wait");
        assert_eq!(waiting.camera.unwrap()[2], 95.);
        assert!(waiting.turn.is_none() && waiting.points.is_empty() && request.png.is_empty());
        assert!(!request.accepts(old, 1., 1.1));
        let before = request.generation;
        request.set_target(locator(false), true, true, 1.1);
        assert!(!request.set_location(before, 1.05, 1.1, pose, vec![1]));
        assert_eq!(request.frame_for(1.1).status, "location");
        request.set_target(
            Target::Status {
                epoch: 0,
                reason: "route_recalculating",
            },
            true,
            true,
            1.2,
        );
        assert_eq!(request.reason(1.2), "route_recalculating");
        request.set_target(active(6), true, true, 1.25);
        assert!(!request.accepts(old, 1., 1.3));
        assert!(request.accepts(request.generation, 1.25, 1.3));
        assert!(request.frame_for(1.3).turn.is_none());
    }

    #[test]
    fn losing_course_or_position_discards_the_previous_locator() {
        let mut request = Request::default();
        let area = |marker| Target::Area {
            awaiting_route: false,
            epoch: 7,
            pose: Position {
                latitude: 37.,
                longitude: 127.,
                bearing: 0.,
            },
            view: 300.,
            marker,
        };
        request.set_target(area(LocationMarker::Arrow), false, true, 1.);
        let Target::Area { pose, .. } = request.target else {
            unreachable!()
        };
        let lifetime = request.lifetime;
        for (now, marker) in [(1., LocationMarker::Dot), (1.1, LocationMarker::Last)] {
            let old = request.generation;
            assert!(request.set_location(old, now, now, pose, vec![1]));
            assert_eq!(request.reason(now), "ready");
            request.set_target(area(marker), false, true, now + 0.1);
            assert_eq!(request.lifetime, lifetime);
            assert!(!request.set_location(old, now, now + 0.1, pose, vec![1]));
            assert!(request.generation > old && request.png.is_empty() && request.frame.is_none());
            assert_eq!(request.reason(now + 0.1), "position");
        }
        let frame = request.frame_for(1.2);
        assert!(frame.points.is_empty() && frame.turn.is_none());
        assert_eq!(frame.status, "last_fix");
        assert_eq!(frame.camera, Some([pose.longitude, pose.latitude, 0.]));
        assert!(request.set_location(request.generation, 1.2, 1.2, pose, vec![2]));
        assert_eq!(request.reason(1.2), "ready");
        assert_eq!(request.reason(3.3), "tiles");
        request.set_target(Target::Off, false, true, 1.3);
        assert!(request.png.is_empty() && request.frame.is_none());
        assert_eq!(request.reason(1.3), "");
    }

    #[test]
    fn new_turn_epoch_and_position_loss_invalidate_inflight_output() {
        let mut request = Request::default();
        let motion = Motion {
            pose: Position {
                latitude: 37.,
                longitude: 127.,
                bearing: 90.,
            },
            speed: 15.,
        };
        let turn = Guidance {
            candidate: TurnCandidate {
                exit: Exit::display(2, 777., true).unwrap(),
                stamp: 1,
            },
            notice: TurnNotice {
                side: 2,
                phase: None,
                distance: 777.,
                city: true,
                confirmed: false,
            },
            last_seen: 1,
            connectable: false,
        };
        let active = |epoch, turn| Target::Active {
            merge: None,
            epoch,
            motion,
            turn,
            view: 600.,
            horizon: 1_000.,
            continuity_lost: false,
            selection_expired: false,
        };
        request.set_target(active(1, None), true, true, 1.);
        let generation = request.generation;
        request.png = vec![1];
        request.set_target(active(1, Some(turn)), true, true, 1.1);
        assert!(request.png.is_empty());
        assert!(!request.accepts(generation, 1., 1.1));
        let generation = request.generation;
        request.set_target(active(2, Some(turn)), true, true, 1.2);
        assert!(!request.accepts(generation, 1.1, 1.2));
        let generation = request.generation;
        request.set_target(
            Target::Status {
                epoch: 2,
                reason: "position",
            },
            true,
            true,
            1.3,
        );
        assert!(!request.accepts(generation, 1.2, 1.3));
        assert_eq!(request.reason(1.3), "position");
    }
    #[test]
    fn hold_with_changed_guidance_has_only_the_new_notice() {
        let mut request = Request::default();
        let hold = |side| Target::Hold {
            epoch: 1,
            motion: Motion {
                pose: Position {
                    latitude: 37.,
                    longitude: 127.,
                    bearing: 90.,
                },
                speed: 0.,
            },
            turn: Some(Guidance {
                candidate: TurnCandidate {
                    exit: Exit::display(side, 100., true).unwrap(),
                    stamp: side as u64,
                },
                notice: TurnNotice {
                    phase: None,
                    side,
                    distance: 100.,
                    city: true,
                    confirmed: false,
                },
                last_seen: side as u64,
                connectable: false,
            }),
            view: 300.,
            continuity_lost: false,
        };
        let Target::Hold {
            epoch,
            motion,
            turn,
            view,
            continuity_lost,
        } = hold(1)
        else {
            unreachable!()
        };
        request.set_target(
            Target::Active {
                merge: None,
                epoch,
                motion,
                turn,
                view,
                horizon: 1_000.,
                continuity_lost,
                selection_expired: false,
            },
            true,
            true,
            1.,
        );
        let active_generation = request.generation;
        let mut previous = request.frame_for(1.);
        previous.points = vec![[0., 0.], [0., 1.]];
        request.frame = Some(previous);
        request.png = vec![1];
        request.set_target(hold(1), true, true, 1.1);
        assert_ne!(request.generation, active_generation);
        assert_eq!(request.frame_for(1.1).points.len(), 2);
        assert_eq!(request.png, [1]);
        let mut updated = hold(1);
        if let Target::Hold { turn: Some(t), .. } = &mut updated {
            t.notice.distance = 89.;
        }
        request.set_target(updated, true, true, 1.2);
        assert!(request.hold_redraw);
        assert_eq!(request.png, [1]);
        assert_eq!(request.reason(1.2), "ready");
        assert_eq!(request.frame_for(1.2).turn.unwrap().distance, 89.);
        let mut phase = request.frame_for(1.2);
        phase.turn.as_mut().unwrap().phase = Some(openpilot_mapsd::display::RampPhase::Merge);
        phase.valid_until = 1.5;
        request.frame = Some(phase);
        assert_eq!(request.frame_for(1.3).valid_until, 1.5);
        request.set_target(updated, true, true, 1.5);
        assert!(request.frame.is_none());
        assert!(!request.hold_redraw);
        request.set_target(hold(2), true, true, 2.);
        let current = request.frame_for(2.);
        assert!(current.points.is_empty());
        assert_eq!(current.turn.unwrap().side, 2);
        assert!(request.png.is_empty());
    }
}
