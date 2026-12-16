//! `ShowNavMap`: a Mapbox map (1) or satellite imagery (2) at the right of
//! the driving view, heading up, with the route and the car.
//!
//! carrot's old map panel rendered Mapbox styles with Qt/MapLibre and was
//! dropped for its CPU cost. Here mapsd keeps raster tiles around the car on
//! the device (`openpilot_mapsd::display`); this decodes a tile file on a
//! worker thread only when it comes near the panel and uploads it once. Every
//! frame then only places up to 16 textures, the route and the car on the
//! GPU, and reads a parameter, the demand file and the route file at most
//! once a second.
use crate::{context::Context, paint::color, params::Read, state::messages};
use openpilot_mapsd::display::{
    self, RouteFrame, Style, DEFAULT_VIEW_METERS, EGO_FRACTION, TILE_PIXELS, ZOOM,
};
use openpilot_startup_ui::renderer::DecodedImage;
use openpilot_ui_framework::{
    draw::{Draw, ImageDraw, PixelBuffer, TextDraw, TextureResource},
    geometry::{Point, Rect},
    text::Font,
    text_layout::float,
    Error,
};
use std::{
    collections::HashMap,
    path::{Path, PathBuf},
    sync::mpsc,
    thread,
    time::SystemTime,
};

const PARAM_EVERY: f64 = 2.0;
const FILE_EVERY: f64 = 1.0;
const ROUTE_EVERY: f64 = 0.25;
/// A missing tile file is looked for again after this long.
const RECHECK: f64 = 1.0;
const STATS_PER_FRAME: usize = 4;
const UPLOADS_PER_FRAME: usize = 1;
const MAX_TEXTURES: usize = 30;
/// Older positions are extrapolated along the heading for at most this long.
const EXTRAPOLATE: f64 = 1.0;

type Key = (u8, u64, u64);

enum Tile {
    Missing { recheck: f64 },
    Decoding,
    Ready(Box<dyn TextureResource>),
    Failed,
}

struct Decoder {
    requests: mpsc::Sender<(Key, PathBuf)>,
    results: mpsc::Receiver<(Key, Result<DecodedImage, String>)>,
}

impl Decoder {
    fn start() -> Result<Self, Error> {
        let (requests, inbox) = mpsc::channel::<(Key, PathBuf)>();
        let (outbox, results) = mpsc::channel();
        // Ends when the panel (the request sender) goes away.
        thread::Builder::new()
            .name("ui-nav-map-decode".into())
            .spawn(move || {
                for (key, path) in inbox {
                    let image = DecodedImage::load(&path).map_err(|e| e.to_string());
                    if outbox.send((key, image)).is_err() {
                        break;
                    }
                }
            })?;
        Ok(Self { requests, results })
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Pose {
    longitude: f64,
    latitude: f64,
    bearing: f64,
    speed: f64,
}

impl Pose {
    fn blend(self, next: Self, t: f64) -> Self {
        let t = t.clamp(0., 1.);
        let delta = (next.bearing - self.bearing + 180.).rem_euclid(360.) - 180.;
        Self {
            longitude: self.longitude + (next.longitude - self.longitude) * t,
            latitude: self.latitude + (next.latitude - self.latitude) * t,
            bearing: (self.bearing + delta * t).rem_euclid(360.),
            speed: 0.,
        }
    }

    /// `seconds` along the heading at the pose's speed.
    fn ahead(self, seconds: f64) -> Self {
        let distance = self.speed * seconds.clamp(0., EXTRAPOLATE);
        let bearing = self.bearing.to_radians();
        Self {
            latitude: self.latitude + distance * bearing.cos() / 111_320.,
            longitude: self.longitude
                + distance * bearing.sin() / (111_320. * self.latitude.to_radians().cos()),
            ..self
        }
    }
}

/// Where a world tile pixel lands on the screen: relative to the car,
/// scaled, then turned so the heading points up.
fn place(ego: Point, ego_world: [f64; 2], world: [f64; 2], scale: f64, bearing: f64) -> Point {
    let (sin, cos) = bearing.to_radians().sin_cos();
    let wrap = display::world_scale();
    let dx = ((world[0] - ego_world[0] + wrap / 2.).rem_euclid(wrap) - wrap / 2.) * scale;
    let dy = (world[1] - ego_world[1]) * scale;
    Point {
        x: ego.x + float(dx * cos + dy * sin),
        y: ego.y + float(-dx * sin + dy * cos),
    }
}

/// The panel at the right of the driving view, below the top HUD row.
fn panel(area: Rect) -> Rect {
    let height = (f64::from(area.height) * 0.62).min(f64::from(area.width) * 0.3);
    let width = height;
    Rect {
        x: float(f64::from(area.x + area.width) - width - 24.),
        y: float(f64::from(area.y + area.height) - height - 150.),
        width: float(width),
        height: float(height),
    }
}

fn modified(path: &Path) -> Option<SystemTime> {
    std::fs::metadata(path).and_then(|m| m.modified()).ok()
}

pub struct NavMap {
    root: PathBuf,
    style: Option<Style>,
    has_token: bool,
    next_param: f64,
    next_demand: f64,
    next_route: f64,
    route_stamp: Option<SystemTime>,
    /// The route in tile pixels.
    route: Vec<[f64; 2]>,
    frame: Option<RouteFrame>,
    tiles: HashMap<Key, Tile>,
    decoder: Option<Decoder>,
    raw: Option<(Pose, f64)>,
    follow: Option<(u64, Pose, Pose, f64)>,
    displayed_view: Option<f64>,
}

impl NavMap {
    pub fn new() -> Self {
        Self {
            root: display::store_root(),
            style: None,
            has_token: false,
            next_param: 0.,
            next_demand: 0.,
            next_route: 0.,
            route_stamp: None,
            route: Vec::new(),
            frame: None,
            tiles: HashMap::new(),
            decoder: None,
            raw: None,
            follow: None,
            displayed_view: None,
        }
    }

    fn refresh(&mut self, context: &Context, now: f64) {
        if now >= self.next_param {
            self.next_param = now + PARAM_EVERY;
            let style =
                Style::from_mode(i64::from(context.params.integer("ShowNavMap").unwrap_or(0)));
            if style != self.style {
                self.style = style;
                // Another style, other images: the textures go; the decoder
                // thread stops with the panel.
                self.tiles.clear();
                self.route_stamp = None;
                self.decoder = None;
                self.route.clear();
                self.frame = None;
                self.displayed_view = None;
                self.follow = None;
            }
            self.has_token = context
                .params
                .bytes("MapboxPublicKey")
                .ok()
                .flatten()
                .is_some_and(|token| !token.trim_ascii().is_empty());
        }
        let Some(style) = self.style else {
            return;
        };
        if now >= self.next_demand {
            self.next_demand = now + FILE_EVERY;
            if let Err(error) = display::write_demand(Path::new(display::DEMAND_PATH), style) {
                eprintln!("ui: nav map demand: {error}");
            }
        }
        if now >= self.next_route {
            self.next_route = now + ROUTE_EVERY;
            let path = Path::new(display::ROUTE_PATH);
            let stamp = modified(path);
            if stamp != self.route_stamp {
                self.route_stamp = stamp;
                self.frame = display::read_frame(path);
                let external;
                let route = if let Some(frame) = &self.frame {
                    &frame.points
                } else {
                    external = display::read_route(path).unwrap_or_default();
                    &external
                };
                self.route = route
                    .iter()
                    .map(|&[lon, lat]| display::world_pixel(lon, lat))
                    .collect();
            }
        }
    }

    /// carrot's own position (carrotMan), moved on along the heading between
    /// its updates so the map glides instead of stepping.
    fn pose(&mut self, context: &Context, now: f64) -> Option<Pose> {
        if let Some(frame) = &self.frame {
            self.raw = None;
            let camera = frame.camera.filter(|&[lon, lat, bearing]| {
                now < frame.valid_until
                    && lon.abs() <= 180.
                    && lat.abs() < 85.
                    && bearing.is_finite()
                    && (lon != 0. || lat != 0.)
            });
            let Some([longitude, latitude, bearing]) = camera else {
                self.follow = None;
                return None;
            };
            let to = Pose {
                longitude,
                latitude,
                bearing,
                speed: 0.,
            };
            if matches!(
                frame.status.as_str(),
                "location" | "last_fix" | "route_wait"
            ) && frame.points.is_empty()
            {
                self.follow = None;
                return Some(to);
            }
            let (epoch, from, previous, at) = self.follow.unwrap_or((frame.epoch, to, to, now));
            let current = from.blend(previous, (now - at) / ROUTE_EVERY);
            let meters = ((previous.longitude - longitude) * latitude.to_radians().cos())
                .hypot(previous.latitude - latitude)
                * 111_320.;
            // Never interpolate across route changes, GPS jumps or stale frames.
            if epoch != frame.epoch || !(0. ..0.75).contains(&(now - at)) || meters >= 45. {
                self.follow = Some((frame.epoch, to, to, now));
                return Some(to);
            }
            if self.follow.is_none() || to != previous {
                self.follow = Some((frame.epoch, current, to, now));
            }
            return Some(current);
        }
        self.follow = None;
        {
            let messages = context.messages.borrow();
            let carrot = messages::carrot_man(&messages.state).ok()?;
            let pose = Pose {
                latitude: f64::from(carrot.get_x_pos_lat()),
                longitude: f64::from(carrot.get_x_pos_lon()),
                bearing: f64::from(carrot.get_x_pos_angle()),
                speed: f64::from(carrot.get_x_pos_speed()).max(0.) / 3.6,
            };
            let usable = pose.latitude.is_finite()
                && pose.longitude.is_finite()
                && pose.bearing.is_finite()
                && (pose.latitude != 0. || pose.longitude != 0.)
                && pose.latitude.abs() < 85.;
            if !usable {
                self.raw = None;
                return None;
            }
            if self.raw.is_none_or(|(raw, _)| raw != pose) {
                self.raw = Some((pose, now));
            }
        }
        self.raw.map(|(pose, at)| pose.ahead(now - at))
    }

    fn load(
        &mut self,
        needed: &[Key],
        fallback: &[Key],
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        let Some(style) = self.style else {
            return Ok(());
        };
        if self.decoder.is_none() {
            self.decoder = Some(Decoder::start()?);
        }
        let Some(decoder) = &self.decoder else {
            return Ok(());
        };
        for _ in 0..UPLOADS_PER_FRAME {
            let Ok((key, image)) = decoder.results.try_recv() else {
                break;
            };
            // A late result for a tile that left the panel is dropped.
            if !matches!(self.tiles.get(&key), Some(Tile::Decoding)) {
                continue;
            }
            let tile = match image {
                Ok(image) => Tile::Ready(draw.upload_image(PixelBuffer {
                    dimensions: (image.width, image.height),
                    rgba: &image.rgba,
                })?),
                Err(error) => {
                    eprintln!("ui: nav map tile {key:?}: {error}");
                    Tile::Failed
                }
            };
            self.tiles.insert(key, tile);
        }
        let mut stats = 0;
        for &key in needed.iter().chain(fallback) {
            let due = match self.tiles.get(&key) {
                None => true,
                Some(Tile::Missing { recheck }) => now >= *recheck,
                Some(_) => false,
            };
            if !due || stats >= STATS_PER_FRAME {
                continue;
            }
            stats += 1;
            let sent = display::stored_tile(&self.root, style, key.0, key.1, key.2)
                .is_some_and(|path| decoder.requests.send((key, path)).is_ok());
            let tile = if sent {
                Tile::Decoding
            } else {
                Tile::Missing {
                    recheck: now + RECHECK,
                }
            };
            self.tiles.insert(key, tile);
        }
        if self.tiles.len() > MAX_TEXTURES {
            self.tiles
                .retain(|key, _| needed.contains(key) || fallback.contains(key));
        }
        Ok(())
    }

    fn label(draw: &mut dyn Draw, text: &str, position: Point, size: f32) -> Result<(), Error> {
        let shadow = Point {
            x: position.x + 2.,
            y: position.y + 2.,
        };
        for (at, tint) in [
            (shadow, color(0, 0, 0, 200)),
            (position, color(235, 235, 235, 230)),
        ] {
            draw.text(TextDraw {
                font: Font::SemiBold,
                text,
                position: at,
                size,
                spacing: 0.,
                color: tint,
            })?;
        }
        Ok(())
    }

    /// Draws the panel inside `area` (the driving view); leaves the scissor
    /// on `area`.
    pub fn draw(
        &mut self,
        context: &Context,
        area: Rect,
        now: f64,
        draw: &mut dyn Draw,
    ) -> Result<(), Error> {
        self.refresh(context, now);
        let Some(style) = self.style else {
            return Ok(());
        };
        let rect = panel(area);
        draw.scissor(Some(rect))?;
        draw.rounded(rect, 0.0, color(18, 22, 30, 235))?;
        let pose = self.pose(context, now);
        let frame = self.frame.as_ref().filter(|frame| now < frame.valid_until);
        let view = frame.map_or(DEFAULT_VIEW_METERS, |frame| frame.view_meters);
        let draw_route = self.frame.is_none() || frame.is_some();
        let notice = frame.and_then(|frame| frame.turn);
        let last_fix = frame.is_some_and(|f| f.status == "last_fix");
        let point_only = last_fix
            || frame.is_some_and(|f| {
                f.status == "location" || (f.status == "route_wait" && f.points.is_empty())
            });
        let status = panel_status(
            self.has_token,
            frame.map(|f| f.status.as_str()),
            pose.is_some(),
        );
        let mut drawn = 0;
        if let Some(pose) = pose {
            let ego = Point {
                x: rect.x + rect.width / 2.,
                y: rect.y + float(f64::from(rect.height) * EGO_FRACTION),
            };
            let ego_world = display::world_pixel(pose.longitude, pose.latitude);
            let needed = display::view_tiles(pose.longitude, pose.latitude, view);
            let previous = self
                .displayed_view
                .filter(|old| display::view_zoom(*old) != display::view_zoom(view));
            let fallback = previous.map_or_else(Vec::new, |old| {
                display::view_tiles(pose.longitude, pose.latitude, old)
            });
            self.load(&needed, &fallback, now, draw)?;
            let ready = |key: &Key| matches!(self.tiles.get(key), Some(Tile::Ready(_)));
            let (view, keys) = match previous {
                Some(old) if !needed.iter().all(ready) && fallback.iter().any(ready) => {
                    // Keep the cached viewport until the new zoom can fill it.
                    (old, &fallback)
                }
                _ => (view, &needed),
            };
            self.displayed_view = Some(view);
            let scale = f64::from(rect.height) / (view / display::meters_per_pixel(pose.latitude));
            for key in keys {
                let Some(Tile::Ready(texture)) = self.tiles.get(key) else {
                    continue;
                };
                let tile = TILE_PIXELS * f64::from(1u32 << (ZOOM - key.0));
                let size = float(tile * scale);
                let corner = [key.1 as f64 * tile, key.2 as f64 * tile];
                let at = place(ego, ego_world, corner, scale, pose.bearing);
                let (width, height) = texture.dimensions();
                draw.image(ImageDraw {
                    id: texture.id(),
                    source: Rect {
                        x: 0.,
                        y: 0.,
                        width: width as f32,
                        height: height as f32,
                    },
                    destination: Rect {
                        x: at.x,
                        y: at.y,
                        width: size,
                        height: size,
                    },
                    origin: Point::default(),
                    rotation: float(-pose.bearing),
                    tint: color(255, 255, 255, 255),
                })?;
                drawn += 1;
            }
            if draw_route {
                for pair in self.route.windows(2) {
                    let start = place(ego, ego_world, pair[0], scale, pose.bearing);
                    let end = place(ego, ego_world, pair[1], scale, pose.bearing);
                    if start.x.max(end.x) >= rect.x
                        && start.x.min(end.x) <= rect.x + rect.width
                        && start.y.max(end.y) >= rect.y
                        && start.y.min(end.y) <= rect.y + rect.height
                    {
                        draw.line(start, end, 12., color(40, 140, 255, 235))?;
                    }
                }
            }
            if !point_only {
                draw.line(
                    ego,
                    Point {
                        x: ego.x,
                        y: ego.y - 34.,
                    },
                    8.,
                    color(255, 255, 255, 255),
                )?;
            }
            if !last_fix {
                draw.circle(ego, 17., color(255, 255, 255, 255))?;
                draw.circle(ego, 12., color(30, 120, 255, 255))?;
            }
        }
        let status = status.or_else(|| (drawn == 0).then_some("Loading map"));
        if let Some(text) = status {
            Self::label(
                draw,
                text,
                Point {
                    x: rect.x + 24.,
                    y: rect.y + 24.,
                },
                34.,
            )?;
        }
        if let Some(notice) = notice {
            let text = notice.label();
            Self::label(
                draw,
                &text,
                Point {
                    x: rect.x + 24.,
                    y: rect.y + rect.height * 0.82,
                },
                34.,
            )?;
        }
        let credit = match style {
            Style::Map => "© Mapbox © OpenStreetMap",
            Style::Satellite => "© Mapbox © OpenStreetMap © Maxar",
        };
        Self::label(
            draw,
            credit,
            Point {
                x: rect.x + 14.,
                y: rect.y + rect.height - 34.,
            },
            22.,
        )?;
        draw.border(rect, 0.0, color(255, 255, 255, 70))?;
        draw.scissor(Some(area))?;
        Ok(())
    }
}

impl Default for NavMap {
    fn default() -> Self {
        Self::new()
    }
}

fn panel_status(has_token: bool, status: Option<&str>, has_pose: bool) -> Option<&'static str> {
    if !has_token {
        return Some("Mapbox token needed (Carrot Web)");
    }
    match status {
        // Recalculation deliberately clears the previous camera and route.
        Some("route_recalculating") => Some("Recalculating route"),
        _ if !has_pose => Some("Waiting for position"),
        Some("last_fix") => Some("LAST FIX"),
        Some("route_position") => Some("Route departure suspected"),
        Some("route_wait") => Some("Waiting for route"),
        Some("position") => Some("Waiting for position"),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EGO: Point = Point { x: 500., y: 500. };

    fn close(point: Point, x: f32, y: f32) -> bool {
        (point.x - x).abs() < 1e-3 && (point.y - y).abs() < 1e-3
    }

    #[test]
    fn recalculating_does_not_require_the_previous_camera() {
        let recalc = Some("route_recalculating");
        assert_eq!(
            panel_status(true, recalc, false),
            Some("Recalculating route")
        );
        assert_eq!(
            panel_status(false, recalc, false),
            Some("Mapbox token needed (Carrot Web)")
        );
        assert_eq!(
            panel_status(true, None, false),
            Some("Waiting for position")
        );
        assert_eq!(
            panel_status(true, Some("route_wait"), true),
            Some("Waiting for route")
        );
        assert_eq!(panel_status(true, Some("active"), true), None);
    }

    #[test]
    fn panel_camera_takes_the_short_turn_and_stops_on_the_measurement() {
        let from = Pose {
            longitude: 127.,
            latitude: 37.,
            bearing: 359.,
            speed: 0.,
        };
        let to = Pose {
            bearing: 1.,
            longitude: 127.0002,
            ..from
        };
        let middle = from.blend(to, 0.5);
        assert_eq!(middle.bearing, 0.);
        assert!((middle.longitude - 127.0001).abs() < 1e-9);
        assert_eq!(from.blend(to, 1.5), to);
    }

    #[test]
    fn heading_points_up() {
        let ego_world = [1000., 1000.];
        // Heading north: a point north (smaller y) is straight above.
        assert!(close(
            place(EGO, ego_world, [1000., 900.], 1., 0.),
            500.,
            400.
        ));
        // Heading east: a point east is straight above, north is to the left.
        assert!(close(
            place(EGO, ego_world, [1100., 1000.], 1., 90.),
            500.,
            400.
        ));
        assert!(close(
            place(EGO, ego_world, [1000., 900.], 1., 90.),
            400.,
            500.
        ));
        // Heading south: north is below; the scale applies.
        assert!(close(
            place(EGO, ego_world, [1000., 900.], 2., 180.),
            500.,
            700.
        ));
    }

    #[test]
    fn extrapolation_moves_along_the_heading_and_stops() {
        let pose = Pose {
            longitude: 127.,
            latitude: 37.5,
            bearing: 90.,
            speed: 20.,
        };
        let moved = pose.ahead(0.5);
        assert!((moved.latitude - 37.5).abs() < 1e-9);
        let metres = (moved.longitude - 127.) * 111_320. * 37.5f64.to_radians().cos();
        assert!((metres - 10.).abs() < 1e-6, "{metres}");
        assert_eq!(pose.ahead(5.), pose.ahead(EXTRAPOLATE));
        assert_eq!(pose.ahead(-1.), pose);
    }

    #[test]
    fn panel_sits_inside_the_view_on_the_right() {
        let area = Rect {
            x: 30.,
            y: 30.,
            width: 2100.,
            height: 1020.,
        };
        let rect = panel(area);
        assert!(rect.x > area.x + area.width / 2.);
        assert!(rect.x + rect.width <= area.x + area.width);
        assert!(rect.y >= area.y && rect.y + rect.height <= area.y + area.height);
        assert!((rect.width - rect.height).abs() < 1e-3);
    }
}
