//! Shared stock display producer. Vector tiles and PNG work run off the model loop.
use super::{monotonic, store_root, Source};
use openpilot_mapsd::{
    display::{RouteFrame, TurnNotice, DEFAULT_VIEW_METERS},
    preview::{self, STOCK_WEB_PATH},
    renderer::{MapRenderer, SIZE},
    stock_display::{Motion, Preview, StockDisplay, TurnCandidate},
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
    Hold {
        epoch: u64,
        motion: Motion,
        turn: Option<Guidance>,
        view: f64,
        continuity_lost: bool,
    },
    Active {
        epoch: u64,
        motion: Motion,
        turn: Option<Guidance>,
        view: f64,
        horizon: f64,
        continuity_lost: bool,
    },
}

impl Target {
    fn epoch(self) -> u64 {
        match self {
            Self::Off => 0,
            Self::Status { epoch, .. } | Self::Hold { epoch, .. } | Self::Active { epoch, .. } => {
                epoch
            }
        }
    }

    fn turn(self) -> Option<Guidance> {
        match self {
            Self::Active { turn, .. } | Self::Hold { turn, .. } => turn,
            _ => None,
        }
    }

    fn key(self) -> (u64, &'static str, Option<(u64, u8, bool, bool)>) {
        let status = if self.active() {
            "active"
        } else {
            self.reason()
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

    fn view(self) -> f64 {
        match self {
            Self::Active { view, .. } | Self::Hold { view, .. } => view,
            _ => DEFAULT_VIEW_METERS,
        }
    }

    fn reason(self) -> &'static str {
        match self {
            Self::Off => "",
            Self::Status { reason, .. } => reason,
            Self::Hold { .. } => "position",
            Self::Active { .. } => "route_match",
        }
    }

    fn active(self) -> bool {
        matches!(self, Self::Hold { .. } | Self::Active { .. })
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
    png: Vec<u8>,
}

impl Request {
    fn invalidate(&mut self) {
        self.generation += 1;
        self.revision += 1;
        self.published = None;
        self.frame = None;
        self.png.clear();
    }

    fn set_target(&mut self, target: Target, panel: bool, web: bool, now: f64) {
        let web = web && target != Target::Off;
        let jumped = self
            .target
            .turn()
            .zip(target.turn())
            .is_some_and(|(old, new)| (old.notice.distance - new.notice.distance).abs() > 25.);
        if self.target.epoch() != target.epoch()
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
        if self.target.key() != target.key()
            || self.target.continuity_lost() != target.continuity_lost()
            || jumped
        {
            self.invalidate();
        } else if matches!(self.target, Target::Hold { .. })
            != matches!(target, Target::Hold { .. })
        {
            // Keep the last frame at a stop, but reject work from before it.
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

    fn visible_frame(&self, now: f64) -> Option<&RouteFrame> {
        self.frame
            .as_ref()
            .filter(|frame| now < frame.valid_until || matches!(self.target, Target::Hold { .. }))
    }

    fn frame_for(&self, now: f64) -> RouteFrame {
        let mut frame = self
            .visible_frame(now)
            .cloned()
            .unwrap_or_else(|| RouteFrame {
                epoch: self.target.epoch(),
                revision: self.revision,
                observed_at: self.updated,
                valid_until: now + FRAME_LIFETIME,
                view_meters: self.target.view(),
                status: self.target.reason().into(),
                turn: self.target.turn().map(|turn| turn.notice),
                points: Vec::new(),
            });
        if matches!(self.target, Target::Hold { .. }) {
            frame.valid_until = now + FRAME_LIFETIME;
        }
        frame
    }

    fn reason(&self, now: f64) -> &'static str {
        if !self.web {
            return "";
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
        if !request.panel || request.target == Target::Off {
            return None;
        }
        Some(request.frame_for(now))
    }
}

fn run(shared: &Weak<Mutex<Request>>, stop: &AtomicBool) {
    let mut remote_revision = None;
    let mut current_lifetime = None;
    let mut tiles = None;
    let mut renderer = MapRenderer::default();
    let mut display = StockDisplay::default();
    while !stop.load(Ordering::Relaxed) {
        let started = monotonic();
        let (target, generation, lifetime, source, web, hold) = {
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
            let hold =
                (matches!(target, Target::Hold { .. }) && request.web && request.png.is_empty())
                    .then(|| request.frame_for(started))
                    .filter(|frame| !frame.points.is_empty() || frame.turn.is_some());
            (
                target,
                request.generation,
                request.lifetime,
                source,
                request.web,
                hold,
            )
        };
        if current_lifetime != Some(lifetime) {
            current_lifetime = Some(lifetime);
            display = StockDisplay::default();
        }
        if let Some(source) = source {
            renderer = MapRenderer::default();
            tiles = HybridTiles::new_web(&store_root(), source, Box::new(monotonic))
                .map_err(|error| eprintln!("mapsd: open stock display tile cache: {error}"))
                .ok();
        }

        if let Target::Active {
            epoch,
            motion,
            turn,
            view,
            horizon,
            continuity_lost,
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
            if let Some(tiles) = tiles.as_mut() {
                tiles.begin_display_frame();
            }
            let result = next_display.update_guidance(
                epoch,
                started,
                motion,
                candidate,
                turn.map_or(0, |turn| turn.last_seen),
                query,
                |pose, query| {
                    let tiles = tiles.as_mut().ok_or_else(|| {
                        openpilot_mapsd::Error::Remote("stock display cache unavailable".into())
                    })?;
                    renderer.stock_guidance_path(tiles, pose, query)
                },
            );
            let (status, points) = match result {
                Ok(Preview::Path(points)) => ("ready", points.to_vec()),
                Ok(Preview::Deviated) => ("route_position", Vec::new()),
                Ok(Preview::NoMatch) => ("route_match", Vec::new()),
                Err(_) => ("tiles", Vec::new()),
            };
            let turn = turn
                .filter(|turn| status != "route_position" && !next_display.passed(turn.candidate))
                .map(|turn| TurnNotice {
                    confirmed: next_display.connected(),
                    ..turn.notice
                });
            let png = if web && status != "route_position" {
                draw(&mut renderer, tiles.as_mut(), motion, view, &points, turn)
            } else {
                Vec::new()
            };
            let Some(shared) = shared.upgrade() else {
                return;
            };
            let Ok(mut request) = shared.lock() else {
                return;
            };
            let now = monotonic();
            if request.accepts(generation, started, now) {
                display = next_display;
                request.revision += 1;
                request.frame = Some(RouteFrame {
                    epoch,
                    revision: request.revision,
                    observed_at: started,
                    valid_until: now + FRAME_LIFETIME,
                    view_meters: view,
                    status: status.into(),
                    turn,
                    points,
                });
                request.png = png;
                if request.web {
                    request.publish(now, true);
                }
            }
        } else if let (Target::Hold { motion, .. }, Some(frame)) = (target, hold) {
            let png = draw(
                &mut renderer,
                tiles.as_mut(),
                motion,
                frame.view_meters,
                &frame.points,
                frame.turn,
            );
            if let Some(shared) = shared.upgrade() {
                if let Ok(mut request) = shared.lock() {
                    let now = monotonic();
                    if request.web
                        && request.generation == generation
                        && matches!(request.target, Target::Hold { .. })
                        && now - request.updated < 1.
                    {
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

fn draw(
    renderer: &mut MapRenderer,
    tiles: Option<&mut HybridTiles<Source>>,
    motion: Motion,
    view: f64,
    points: &[[f64; 2]],
    turn: Option<TurnNotice>,
) -> Vec<u8> {
    let image = match tiles.and_then(|tiles| {
        renderer
            .render_guidance(tiles, motion.pose, points, view)
            .ok()
    }) {
        Some(result) if result.valid_display() || (points.is_empty() && turn.is_some()) => {
            result.image
        }
        _ if points.is_empty() && turn.is_some() => vec![0; SIZE * SIZE],
        _ => return Vec::new(),
    };
    encode_notice(image, turn)
}

fn encode_notice(mut image: Vec<u8>, turn: Option<TurnNotice>) -> Vec<u8> {
    if let Some(turn) = turn {
        preview::draw_turn_label(&mut image, SIZE, &turn.label());
    }
    preview::encode_gray(&image, SIZE as u32, SIZE as u32).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use openpilot_mapsd::{renderer::Position, stock_route::Exit};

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
                distance: 777.,
                city: true,
                confirmed: false,
            },
            last_seen: 1,
            connectable: false,
        };
        let active = |epoch, turn| Target::Active {
            epoch,
            motion,
            turn,
            view: 600.,
            horizon: 1_000.,
            continuity_lost: false,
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
                epoch,
                motion,
                turn,
                view,
                horizon: 1_000.,
                continuity_lost,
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
        request.set_target(hold(2), true, true, 2.);
        let current = request.frame_for(2.);
        assert!(current.points.is_empty());
        assert_eq!(current.turn.unwrap().side, 2);
        assert!(request.png.is_empty());
    }
}
