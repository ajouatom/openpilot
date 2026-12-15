//! Deterministic CPU rasterization of roads and the route (carrot
//! `renderer.py`): 1 m per pixel, the ego three quarters down the frame,
//! white roads whose casings widen the stroke, bridges cutting over the
//! roads beneath, a grey route and a white ego arrow.
use crate::{
    stock_route::{GuidanceMatch, MatchFailure},
    vector_tile::{HighwayRoad, Road},
    Error,
};
use std::collections::{HashMap, VecDeque};

pub const SIZE: usize = 256;
pub const ZOOM: u8 = 15;
const METERS_PER_PIXEL: f64 = 1.0;
const DISPLAY_METERS_PER_PIXEL: f64 = 2.7;
const FORWARD_OFFSET: f64 = 64.0;
const EARTH_CIRCUMFERENCE: f64 = 40_075_016.685_578_49;
const ROAD_INTENSITY: u8 = 255;
const ROUTE_INTENSITY: u8 = 128;
const ROUTE_WIDTH: f64 = 5.0;
const CUT_WIDTH: f64 = 3.0;
const MAX_ROAD_DISTANCE: f64 = 100.0;
const ARROW: [[f64; 2]; 4] = [[0., -9.], [7., 7.], [0., 3.], [-7., 7.]];
const ARROW_OUTLINE: f64 = 2.0;

fn interpolate_width(zoom: f64, stops: &[f64]) -> f64 {
    let mut pairs = stops.chunks_exact(2);
    let mut left = pairs.next().expect("width stops");
    if zoom <= left[0] || zoom.is_nan() {
        return left[1];
    }
    for right in pairs {
        if zoom <= right[0] {
            let rise = 1.5f64.powf(zoom - left[0]) - 1.;
            let span = 1.5f64.powf(right[0] - left[0]) - 1.;
            return left[1] + (rise / span) * (right[1] - left[1]);
        }
        left = right;
    }
    left[1]
}

/// (interior, casing) width stops per training road class.
const STYLES: [(&[f64], &[f64]); 5] = [
    (&[5., 0.75, 18., 32.], &[10., 1., 18., 2.]), // motorway, trunk, primary
    (&[5., 0.1, 18., 26.], &[10., 0.75, 18., 2.]), // secondary, tertiary
    (&[12., 0.5, 14., 2., 18., 18.], &[12., 0.75, 20., 2.]), // streets
    (&[14., 0.5, 18., 12.], &[12., 0.75, 20., 2.]), // service, minor links
    (&[14., 1., 18., 12.], &[12., 0.75, 20., 2.]), // track
];

fn road_style(road: &Road) -> Option<usize> {
    let detail = road.detail.as_str();
    if matches!(detail, "platform" | "pier" | "raceway") {
        return None;
    }
    if matches!(detail, "motorway" | "trunk" | "primary")
        || (detail.is_empty() && road.kind == "highway")
    {
        return Some(0);
    }
    if matches!(detail, "secondary" | "tertiary")
        || (detail.is_empty() && road.kind == "major_road")
    {
        return Some(1);
    }
    if detail == "track" {
        return Some(4);
    }
    if matches!(
        detail,
        "secondary_link" | "tertiary_link" | "service" | "driveway" | "parking_aisle" | "alley"
    ) || (road.kind == "other" && detail != "living_street")
    {
        return Some(3);
    }
    Some(2)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Position {
    pub latitude: f64,
    pub longitude: f64,
    /// Degrees clockwise from north.
    pub bearing: f64,
}

/// Web-only markers, never model inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LocationMarker {
    Dot,
    Arrow,
    Last,
}

enum RenderMode {
    Model,
    Display,
    Background,
}

/// One road segment in normalized Web Mercator.
#[derive(Clone, Copy)]
struct Segment {
    start: [f64; 2],
    end: [f64; 2],
    style: u8,
    level: i8,
    /// Round caps at (start, end): only at a polyline's ends.
    caps: [bool; 2],
    oneway: i8,
    mainline: bool,
    highway: HighwayRoad,
}

pub fn mercator(longitude: f64, latitude: f64) -> [f64; 2] {
    let y = (1. - latitude.to_radians().tan().asinh() / std::f64::consts::PI) / 2.;
    [(longitude + 180.) / 360., y]
}

fn projector(
    origin: [f64; 2],
    position: &Position,
    meters_per_pixel: f64,
    forward_offset: f64,
) -> impl Fn([f64; 2]) -> [f64; 2] {
    let scale = EARTH_CIRCUMFERENCE * position.latitude.to_radians().cos();
    let angle = position.bearing.to_radians();
    let (sin, cos) = (angle.sin(), angle.cos());
    move |point| {
        let east = ((point[0] - origin[0] + 0.5).rem_euclid(1.0) - 0.5) * scale;
        let north = -(point[1] - origin[1]) * scale;
        let right = east * cos - north * sin;
        let forward = east * sin + north * cos;
        [
            SIZE as f64 / 2. + right / meters_per_pixel,
            SIZE as f64 / 2. - (forward - forward_offset * meters_per_pixel) / meters_per_pixel,
        ]
    }
}

/// Strokes with round joins and one pixel of analytic edge antialiasing.
/// Max blending unless `overlay`, which replaces the pixels beneath.
fn draw_segment(
    image: &mut [u8],
    start: [f64; 2],
    end: [f64; 2],
    radius: f64,
    intensity: u8,
    overlay: bool,
    caps: [bool; 2],
) {
    let reach = radius + 1.;
    let edge = radius + 0.5;
    let x0 = (start[0].min(end[0]) - reach).floor().max(0.) as i64;
    let y0 = (start[1].min(end[1]) - reach).floor().max(0.) as i64;
    let x1 = ((start[0].max(end[0]) + reach).ceil() as i64).min(SIZE as i64 - 1);
    let y1 = ((start[1].max(end[1]) + reach).ceil() as i64).min(SIZE as i64 - 1);
    if x1 < x0 || y1 < y0 {
        return;
    }
    let (dx, dy) = (end[0] - start[0], end[1] - start[1]);
    let length2 = (dx * dx + dy * dy).max(1e-12);
    for y in y0..=y1 {
        let py = y as f64 + 0.5 - start[1];
        let row = y as usize * SIZE;
        for x in x0..=x1 {
            let px = x as f64 + 0.5 - start[0];
            let along = (px * dx + py * dy) / length2;
            if (!caps[0] && along < 0.) || (!caps[1] && along > 1.) {
                continue;
            }
            let t = along.clamp(0., 1.);
            let (ex, ey) = (px - t * dx, py - t * dy);
            // Pixels outside either axis already have zero coverage.
            if ex.abs() >= edge || ey.abs() >= edge {
                continue;
            }
            let alpha = (edge - ex.hypot(ey)).clamp(0., 1.);
            let pixel = &mut image[row + x as usize];
            if overlay {
                *pixel =
                    (f64::from(*pixel) * (1. - alpha) + f64::from(intensity) * alpha).round() as u8;
            } else {
                *pixel = (*pixel).max((alpha * f64::from(intensity)).round() as u8);
            }
        }
    }
}

fn draw_vehicle(image: &mut [u8], center: [f64; 2]) {
    let arrow = ARROW.map(|p| [p[0] + center[0], p[1] + center[1]]);
    let bounds = |axis: usize| {
        let values = arrow.iter().map(|p| p[axis]);
        let low = values.clone().fold(f64::INFINITY, f64::min);
        let high = values.fold(f64::NEG_INFINITY, f64::max);
        let from = (low.floor() - 2.).max(0.) as usize;
        let to = ((high.ceil() + 2.) as usize).min(SIZE);
        from..to
    };
    let columns = bounds(0);
    let inside = |a: [f64; 2], b: [f64; 2], c: [f64; 2], px: f64, py: f64| {
        let side =
            |p: [f64; 2], q: [f64; 2]| (q[0] - p[0]) * (py - p[1]) - (q[1] - p[1]) * (px - p[0]);
        let s = [side(a, b), side(b, c), side(c, a)];
        s.iter().all(|v| *v >= 0.) || s.iter().all(|v| *v <= 0.)
    };
    for y in bounds(1) {
        for x in columns.clone() {
            let (px, py) = (x as f64 + 0.5, y as f64 + 0.5);
            if inside(arrow[0], arrow[1], arrow[2], px, py)
                || inside(arrow[0], arrow[2], arrow[3], px, py)
            {
                image[y * SIZE + x] = 255;
            }
        }
    }
    for i in 0..4 {
        draw_segment(
            image,
            arrow[i],
            arrow[(i + 1) % 4],
            ARROW_OUTLINE / 2.,
            0,
            true,
            [true, true],
        );
    }
}

fn nearest_distance(point: [f64; 2], segments: impl Iterator<Item = ([f64; 2], [f64; 2])>) -> f64 {
    segments
        .map(|(s, e)| {
            let d = [e[0] - s[0], e[1] - s[1]];
            let dot = (point[0] - s[0]) * d[0] + (point[1] - s[1]) * d[1];
            let length2 = (d[0] * d[0] + d[1] * d[1]).max(1e-12);
            let t = (dot / length2).clamp(0., 1.);
            (s[0] + t * d[0] - point[0]).hypot(s[1] + t * d[1] - point[1])
        })
        .fold(f64::INFINITY, f64::min)
}

/// Decompressed MVT tiles at ZOOM, from wherever they are kept.
pub trait TileSource {
    /// Ok(None): no such tile (sea, outside the archive). Err: unavailable now.
    fn tile(&mut self, z: u8, x: u64, y: u64) -> Result<Option<Vec<u8>>, Error>;
}

pub struct RenderResult {
    pub image: Vec<u8>,
    pub complete: bool,
    pub route_present: bool,
    pub road_distance: f64,
}

impl RenderResult {
    pub fn valid(&self) -> bool {
        self.complete && self.valid_display()
    }

    pub fn valid_display(&self) -> bool {
        self.route_present && self.road_distance <= MAX_ROAD_DISTANCE
    }
}

struct DecodedTile {
    segments: Vec<Segment>,
    empty_payload: bool,
}

/// Decoded segments per tile; a small LRU.
pub struct MapRenderer {
    cache: HashMap<(u64, u64), Option<DecodedTile>>,
    order: VecDeque<(u64, u64)>,
}

impl Default for MapRenderer {
    fn default() -> Self {
        Self {
            cache: HashMap::new(),
            order: VecDeque::new(),
        }
    }
}

impl MapRenderer {
    fn roads(
        &mut self,
        source: &mut dyn TileSource,
        x: u64,
        y: u64,
    ) -> Result<Option<&DecodedTile>, Error> {
        let key = (x, y);
        if let Some(index) = self.order.iter().rposition(|&tile| tile == key) {
            self.order.remove(index);
            self.order.push_back(key);
        } else {
            let segments = match source.tile(ZOOM, x, y)? {
                None => None,
                Some(data) => {
                    let scale = (1u64 << ZOOM) as f64;
                    let mut segments = Vec::new();
                    for road in crate::vector_tile::decode_roads(&data)? {
                        let Some(style) = road_style(&road) else {
                            continue;
                        };
                        let level = if road.bridge {
                            1
                        } else if road.tunnel {
                            -1
                        } else {
                            0
                        };
                        let n = road.points.len() - 1;
                        let to = |p: [f64; 2]| {
                            let extent = f64::from(road.extent);
                            [
                                (p[0] / extent + x as f64) / scale,
                                (p[1] / extent + y as f64) / scale,
                            ]
                        };
                        for i in 0..n {
                            segments.push(Segment {
                                start: to(road.points[i]),
                                end: to(road.points[i + 1]),
                                style: style as u8,
                                level,
                                caps: [i == 0, i == n - 1],
                                oneway: road.oneway,
                                mainline: matches!(road.detail.as_str(), "motorway" | "trunk"),
                                highway: road.highway_road(),
                            });
                        }
                    }
                    Some(DecodedTile {
                        segments,
                        empty_payload: data.is_empty(),
                    })
                }
            };
            if self.order.len() >= 128 {
                if let Some(old) = self.order.pop_front() {
                    self.cache.remove(&old);
                }
            }
            self.order.push_back(key);
            self.cache.insert(key, segments);
        }
        Ok(self.cache[&key].as_ref())
    }

    /// Tiles covering the view for every heading, and whether all exist on the map.
    pub fn view_tiles(longitude: f64, latitude: f64) -> (Vec<(u64, u64)>, bool) {
        Self::tiles_at_scale(longitude, latitude, METERS_PER_PIXEL)
    }

    fn tiles_at_scale(
        longitude: f64,
        latitude: f64,
        meters_per_pixel: f64,
    ) -> (Vec<(u64, u64)>, bool) {
        let radius = (SIZE as f64 / 2f64.sqrt() + FORWARD_OFFSET) * meters_per_pixel + 16.;
        Self::tiles_in_radius(longitude, latitude, radius)
    }

    fn tiles_in_radius(longitude: f64, latitude: f64, radius: f64) -> (Vec<(u64, u64)>, bool) {
        // Outside the Web Mercator domain the polar scale approaches zero.
        // Do not construct an unbounded tile range around such a fix.
        if !(-90.0..=90.0).contains(&latitude) || !(-180.0..=180.0).contains(&longitude) {
            return (Vec::new(), false);
        }
        let origin = mercator(longitude, latitude);
        if !(0.0..=1.0).contains(&origin[1]) {
            return (Vec::new(), false);
        }
        let radius = radius / (EARTH_CIRCUMFERENCE * latitude.to_radians().cos());
        let count = 1i64 << ZOOM;
        let low = origin.map(|p| ((p - radius) * count as f64).floor() as i64);
        let high = origin.map(|p| ((p + radius) * count as f64).floor() as i64);
        let mut tiles = Vec::new();
        for y in low[1]..=high[1] {
            for x in low[0]..=high[0] {
                if (0..count).contains(&y) {
                    tiles.push((x.rem_euclid(count) as u64, y as u64));
                }
            }
        }
        let expected = ((high[0] - low[0] + 1) * (high[1] - low[1] + 1)) as usize;
        let complete = tiles.len() == expected;
        (tiles, complete)
    }

    pub fn stock_route(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        exit: crate::stock_route::Exit,
    ) -> Result<Option<Vec<[f64; 2]>>, Error> {
        Ok(self
            .match_stock_route(source, position, exit)?
            .map(|path| path.points))
    }

    pub fn match_stock_route(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        exit: crate::stock_route::Exit,
    ) -> Result<Option<crate::stock_route::DisplayPath>, Error> {
        Ok(self
            .stock_edges(
                source,
                position,
                Self::view_tiles(position.longitude, position.latitude),
                false,
            )?
            .and_then(|roads| crate::stock_route::synthesize(position, exit, roads.into_iter())))
    }

    pub fn stock_display_path(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        exit: Option<crate::stock_route::Exit>,
    ) -> Result<Option<crate::stock_route::DisplayPath>, Error> {
        Ok(self
            .stock_edges(
                source,
                position,
                Self::tiles_at_scale(
                    position.longitude,
                    position.latitude,
                    DISPLAY_METERS_PER_PIXEL,
                ),
                true,
            )?
            .and_then(|roads| {
                crate::stock_route::synthesize_display(position, exit, roads.into_iter())
            }))
    }

    pub fn stock_guidance_path(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        request: crate::stock_route::DisplayRequest,
    ) -> Result<Option<crate::stock_route::DisplayPath>, Error> {
        Ok(self.stock_guidance_match(source, position, request)?.path)
    }

    pub fn stock_guidance_match(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        mut request: crate::stock_route::DisplayRequest,
    ) -> Result<GuidanceMatch, Error> {
        if request.horizon > 1_000. && !self.on_highway_mainline(source, position) {
            request.horizon = 1_000.;
        }
        let (mut tiles, complete) =
            Self::tiles_in_radius(position.longitude, position.latitude, request.radius());
        let critical = Self::tiles_in_radius(
            position.longitude,
            position.latitude,
            request.connection_radius(),
        )
        .0;
        let scale = f64::from(1u32 << ZOOM);
        let origin = mercator(position.longitude, position.latitude).map(|p| p * scale);
        tiles.sort_by(|&(x, y), &(u, v)| {
            let distance = |x: u64, y: u64| {
                let dx = (x as f64 + 0.5 - origin[0] + scale / 2.).rem_euclid(scale) - scale / 2.;
                dx.hypot(y as f64 + 0.5 - origin[1])
            };
            distance(x, y).total_cmp(&distance(u, v))
        });
        let Some((roads, covered, all_covered)) =
            self.read_stock_edges(source, position, (tiles, complete), true, &critical)?
        else {
            return Ok(GuidanceMatch::failed(MatchFailure::TileCoverage));
        };
        let mut matched = crate::stock_route::synthesize_guidance(
            position,
            crate::stock_route::DisplayRequest {
                connectable: request.connectable && covered,
                ..request
            },
            all_covered,
            roads.into_iter(),
        );
        if request.connectable && request.turn.is_some() && !covered {
            matched.failure = Some(MatchFailure::TileCoverage);
        }
        Ok(matched)
    }

    fn on_highway_mainline(&mut self, source: &mut dyn TileSource, position: Position) -> bool {
        let (mut tile, _) = Self::tiles_in_radius(position.longitude, position.latitude, 0.);
        let Some((x, y)) = tile.pop() else {
            return false;
        };
        let Ok(Some(tile)) = self.roads(source, x, y) else {
            return false;
        };
        let origin = mercator(position.longitude, position.latitude);
        let project = projector(origin, &position, 1., 0.);
        let center = [SIZE as f64 / 2.; 2];
        tile.segments
            .iter()
            .filter_map(|edge| {
                let (a, b) = (project(edge.start), project(edge.end));
                let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
                let bearing_error = dx.atan2(-dy).to_degrees().abs();
                let error = match edge.oneway {
                    1 => bearing_error,
                    -1 => 180. - bearing_error,
                    _ => bearing_error.min(180. - bearing_error),
                };
                let meters = nearest_distance(center, std::iter::once((a, b)));
                (meters <= 10. && error <= 40.).then_some((meters + error * 0.25, edge.mainline))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .is_some_and(|(_, mainline)| mainline)
    }

    fn stock_edges(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        tiles: (Vec<(u64, u64)>, bool),
        partial: bool,
    ) -> Result<Option<Vec<crate::stock_route::RoadEdge>>, Error> {
        Ok(self
            .read_stock_edges(source, position, tiles, partial, &[])?
            .map(|(roads, _, _)| roads))
    }

    fn read_stock_edges(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        (tiles, complete): (Vec<(u64, u64)>, bool),
        partial: bool,
        critical: &[(u64, u64)],
    ) -> Result<Option<(Vec<crate::stock_route::RoadEdge>, bool, bool)>, Error> {
        if !complete {
            return Ok(None);
        }
        let scale = (1u64 << ZOOM) as f64;
        let [lon, lat] = mercator(position.longitude, position.latitude);
        let ego_tile = (((lon * scale) as u64) % (1 << ZOOM), (lat * scale) as u64);
        let mut roads = Vec::new();
        let mut covered = true;
        let mut all_covered = true;
        for (x, y) in tiles {
            let segments = match self.roads(source, x, y) {
                // A cached Mapbox 404 can fill a background, but must not
                // supply new road coverage to the strict stock matcher.
                Ok(Some(tile)) if !partial && tile.empty_payload => return Ok(None),
                Ok(Some(tile)) => &tile.segments,
                Ok(None) if partial && (x, y) != ego_tile => continue,
                Err(_) if partial && (x, y) != ego_tile => {
                    covered &= !critical.contains(&(x, y));
                    all_covered = false;
                    continue;
                }
                Ok(None) => return Ok(None),
                Err(error) => return Err(error),
            };
            roads.extend(segments.iter().filter(|s| s.style <= 3).map(|s| {
                crate::stock_route::RoadEdge {
                    start: s.start,
                    end: s.end,
                    level: s.level,
                    caps: s.caps,
                    oneway: s.oneway,
                    highway: s.highway,
                }
            }));
        }
        Ok(Some((roads, covered, all_covered)))
    }

    pub fn render(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        route: Option<&[[f64; 2]]>,
    ) -> Result<RenderResult, Error> {
        self.render_at_scale(
            source,
            position,
            route,
            METERS_PER_PIXEL,
            FORWARD_OFFSET,
            RenderMode::Model,
        )
    }

    pub fn render_display(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        route: &[[f64; 2]],
    ) -> Result<RenderResult, Error> {
        self.render_at_scale(
            source,
            position,
            Some(route),
            DISPLAY_METERS_PER_PIXEL,
            FORWARD_OFFSET,
            RenderMode::Display,
        )
    }

    pub fn render_guidance(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        route: &[[f64; 2]],
        view_meters: f64,
    ) -> Result<RenderResult, Error> {
        self.render_at_scale(
            source,
            position,
            Some(route),
            view_meters / SIZE as f64,
            SIZE as f64 * (crate::display::EGO_FRACTION - 0.5),
            RenderMode::Display,
        )
    }

    /// North-up, unlabelled display background. Use only the display worker's
    /// cached tiles, never acquire another network tile while preparing it.
    pub fn follow_background(
        &mut self,
        center: Position,
        width: f64,
    ) -> Result<RenderResult, Error> {
        struct CachedOnly;
        impl TileSource for CachedOnly {
            fn tile(&mut self, _: u8, _: u64, _: u64) -> Result<Option<Vec<u8>>, Error> {
                // Do not insert a negative cache entry on a miss.
                Err(Error::Remote("outside display cache".into()))
            }
        }
        self.render_at_scale(
            &mut CachedOnly,
            Position {
                bearing: 0.,
                ..center
            },
            None,
            width / SIZE as f64,
            0.,
            RenderMode::Background,
        )
    }

    /// Road pixels must exist before drawing a locator. An arrow on an
    /// empty tile would make the web client report a misleading ready map.
    pub fn render_location(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        view_meters: f64,
        marker: LocationMarker,
    ) -> Result<Option<Vec<u8>>, Error> {
        let center = SIZE as f64 / 2.;
        let offset = if marker == LocationMarker::Dot {
            0.
        } else {
            SIZE as f64 * (crate::display::EGO_FRACTION - 0.5)
        };
        let mut image = self
            .render_at_scale(
                source,
                position,
                None,
                view_meters / SIZE as f64,
                offset,
                RenderMode::Background,
            )?
            .image;
        if !image.iter().any(|&byte| byte != 0) {
            return Ok(None);
        }
        let ego = [center, center + offset];
        match marker {
            LocationMarker::Dot => {
                draw_segment(&mut image, ego, ego, 7., 0, true, [true; 2]);
                draw_segment(&mut image, ego, ego, 4., 255, true, [true; 2]);
            }
            LocationMarker::Arrow => draw_vehicle(&mut image, ego),
            LocationMarker::Last => {}
        }
        Ok(Some(image))
    }

    fn render_at_scale(
        &mut self,
        source: &mut dyn TileSource,
        position: Position,
        route: Option<&[[f64; 2]]>,
        meters_per_pixel: f64,
        forward_offset: f64,
        mode: RenderMode,
    ) -> Result<RenderResult, Error> {
        let partial = !matches!(mode, RenderMode::Model);
        let mut image = vec![0u8; SIZE * SIZE];
        let (wanted, mut complete) =
            Self::tiles_at_scale(position.longitude, position.latitude, meters_per_pixel);
        if wanted.is_empty() || !position.bearing.is_finite() {
            return Ok(RenderResult {
                image,
                complete: false,
                route_present: false,
                road_distance: f64::INFINITY,
            });
        }
        let origin = mercator(position.longitude, position.latitude);
        let project = projector(origin, &position, meters_per_pixel, forward_offset);
        let scale = position.latitude.to_radians().cos() * EARTH_CIRCUMFERENCE;
        let style_zoom = (scale / (256. * meters_per_pixel)).log2() - 1.;
        let widths = STYLES.map(|(inner, casing)| {
            [
                interpolate_width(style_zoom, inner),
                interpolate_width(style_zoom, casing),
            ]
        });
        let mut projected: Vec<([f64; 2], [f64; 2], f64, i8, [bool; 2])> = Vec::new();
        for (x, y) in wanted {
            match self.roads(source, x, y) {
                Ok(None) => complete = false,
                Err(_) if partial => complete = false,
                Err(error) => return Err(error),
                Ok(Some(tile)) => {
                    for s in &tile.segments {
                        let [inner, casing] = widths[s.style as usize];
                        let width = inner + if s.level < 0 { 0. } else { 2. * casing };
                        projected.push((project(s.start), project(s.end), width, s.level, s.caps));
                    }
                }
            }
        }
        let center = SIZE as f64 / 2.;
        let ego = [center, center + forward_offset];
        let lines = projected.iter().map(|p| (p.0, p.1));
        let road_distance = nearest_distance(ego, lines) * meters_per_pixel;
        let min_level = projected.iter().map(|p| p.3).min().unwrap_or(0);
        for level in [-1i8, 0, 1] {
            let chosen = projected.iter().filter(|p| p.3 == level);
            if level > min_level {
                for p in chosen.clone() {
                    draw_segment(
                        &mut image,
                        p.0,
                        p.1,
                        (p.2 + CUT_WIDTH) / 2.,
                        0,
                        true,
                        [!p.4[0], !p.4[1]],
                    );
                }
            }
            for p in chosen {
                draw_segment(
                    &mut image,
                    p.0,
                    p.1,
                    p.2 / 2.,
                    ROAD_INTENSITY,
                    false,
                    [true, true],
                );
            }
        }
        let route_present = route.is_some_and(|r| r.len() >= 2);
        if let Some(route) = route.filter(|r| r.len() >= 2) {
            let mut previous = project(mercator(route[0][0], route[0][1]));
            for point in &route[1..] {
                let next = project(mercator(point[0], point[1]));
                draw_segment(
                    &mut image,
                    previous,
                    next,
                    ROUTE_WIDTH / 2.,
                    ROUTE_INTENSITY,
                    true,
                    [true, true],
                );
                previous = next;
            }
        }
        if !matches!(mode, RenderMode::Background) {
            draw_vehicle(&mut image, ego);
        }
        Ok(RenderResult {
            image,
            complete,
            route_present,
            road_distance,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Empty;
    impl TileSource for Empty {
        fn tile(&mut self, _: u8, _: u64, _: u64) -> Result<Option<Vec<u8>>, Error> {
            Ok(Some(Vec::new()))
        }
    }

    #[test]
    fn polar_or_nonfinite_fixes_cannot_produce_a_complete_map() {
        for latitude in [-90., -89., 89., 90., f64::NAN, f64::INFINITY] {
            let (tiles, complete) = MapRenderer::view_tiles(0., latitude);
            assert!(!complete && tiles.is_empty());
        }
        assert!(!MapRenderer::view_tiles(f64::NAN, 37.).1);
        let (tiles, complete) = MapRenderer::view_tiles(180., 0.);
        assert!(complete);
        assert!(tiles.iter().any(|&(x, _)| x == 0));
        assert!(tiles.iter().any(|&(x, _)| x == (1 << ZOOM) - 1));
    }

    #[test]
    fn road_width_matches_the_stops_and_exponential_interpolation() {
        let stops = STYLES[2].0;
        assert_eq!(interpolate_width(10., stops), 0.5);
        assert_eq!(interpolate_width(14., stops), 2.);
        assert_eq!(interpolate_width(21., stops), 18.);
        assert!((interpolate_width(13., stops) - 1.1).abs() < 1e-12);
    }

    #[test]
    fn a_recently_drawn_tile_survives_cache_rollover() -> Result<(), Error> {
        let mut renderer = MapRenderer::default();
        for x in 0..128 {
            assert!(renderer.roads(&mut Empty, x, 0)?.is_some());
        }
        assert!(renderer.roads(&mut Empty, 0, 0)?.is_some());
        assert!(renderer.roads(&mut Empty, 128, 0)?.is_some());
        assert!(renderer.cache.contains_key(&(0, 0)));
        assert!(!renderer.cache.contains_key(&(1, 0)));
        assert_eq!(renderer.order.len(), 128);
        Ok(())
    }

    #[test]
    fn negative_cache_can_fill_a_background_but_never_proves_stock_coverage() {
        let mut renderer = MapRenderer::default();
        let pose = Position {
            latitude: 37.5,
            longitude: 127.,
            bearing: 0.,
        };
        let area = MapRenderer::view_tiles(pose.longitude, pose.latitude);
        assert!(renderer.render(&mut Empty, pose, None).unwrap().complete);
        assert!(renderer
            .stock_edges(&mut Empty, pose, area.clone(), false)
            .unwrap()
            .is_none());
        assert!(renderer
            .stock_edges(&mut Empty, pose, area, true)
            .unwrap()
            .unwrap()
            .is_empty());
    }

    #[test]
    fn locator_requires_roads_and_last_fix_has_no_vehicle_or_route() {
        let mut renderer = MapRenderer::default();
        let pose = Position {
            latitude: 37.5,
            longitude: 127.,
            bearing: 0.,
        };
        let view = 300.;
        assert!(renderer
            .render_location(&mut Empty, pose, view, LocationMarker::Dot)
            .unwrap()
            .is_none());
        let tile = renderer.order[0];
        renderer.cache.insert(
            tile,
            Some(DecodedTile {
                empty_payload: false,
                segments: vec![Segment {
                    start: mercator(126.999, 37.5004),
                    end: mercator(127.001, 37.5004),
                    style: 1,
                    level: -1,
                    caps: [true, true],
                    oneway: 0,
                    mainline: true,
                    highway: HighwayRoad::Other,
                }],
            }),
        );
        let before = renderer.render(&mut Empty, pose, None).unwrap();
        let mut background = |marker| {
            renderer
                .render_location(&mut Empty, pose, view, marker)
                .unwrap()
                .unwrap()
        };
        let dot = background(LocationMarker::Dot);
        let arrow = background(LocationMarker::Arrow);
        let last = background(LocationMarker::Last);
        assert_eq!(dot[(SIZE / 2) * SIZE + SIZE / 2], 255);
        assert_ne!(dot, arrow);
        assert!(last.iter().any(|&x| x > 0));
        let center = SIZE as f64 / 2.;
        let ahead = SIZE as f64 * crate::display::EGO_FRACTION;
        let ego = (ahead as usize) * SIZE + SIZE / 2;
        assert_eq!(last[ego], 0);
        assert_eq!(arrow[ego], 255);
        let mut expected = last;
        draw_vehicle(&mut expected, [center, ahead]);
        assert_eq!(arrow, expected);
        let after = renderer.render(&mut Empty, pose, None).unwrap();
        assert!(!after.valid() && !after.route_present);
        assert_eq!(before.image, after.image);
    }

    #[test]
    fn renders_the_route_and_ego_arrow_on_an_empty_map() {
        let mut renderer = MapRenderer::default();
        let position = Position {
            latitude: 37.5,
            longitude: 127.0,
            bearing: 0.,
        };
        let route = [[127.0, 37.499], [127.0, 37.501]];
        let result = renderer.render(&mut Empty, position, Some(&route)).unwrap();
        assert!(result.complete && result.route_present);
        assert!(!result.valid(), "no road near the ego");
        // The route runs straight up the centre column; the arrow is white.
        assert_eq!(result.image[100 * SIZE + 128], ROUTE_INTENSITY);
        assert_eq!(result.image[(128 + 64) * SIZE + 128], 255);
        assert_eq!(result.image[10 * SIZE + 10], 0);
    }

    #[test]
    fn projection_puts_the_ego_three_quarters_down() {
        let position = Position {
            latitude: 37.5,
            longitude: 127.0,
            bearing: 90.,
        };
        let origin = mercator(127.0, 37.5);
        let project = projector(origin, &position, METERS_PER_PIXEL, FORWARD_OFFSET);
        let p = project(origin);
        assert!((p[0] - 128.).abs() < 1e-9 && (p[1] - 192.).abs() < 1e-9);
    }

    #[test]
    fn display_only_paths_do_not_change_model_map_bytes() {
        let mut model = MapRenderer::default();
        let mut web = MapRenderer::default();
        let position = Position {
            latitude: 37.5,
            longitude: 127.0,
            bearing: 17.,
        };
        let turn = [[127.0, 37.499], [127.001, 37.501], [127.0015, 37.501]];
        let straight = [[127.0, 37.499], [127.0, 37.503]];
        let before = model.render(&mut Empty, position, Some(&turn)).unwrap();
        for route in [&straight[..], &turn[..]] {
            let display = web.render_display(&mut Empty, position, route).unwrap();
            assert_ne!(display.image, before.image);
            let unchanged = model.render(&mut Empty, position, Some(&turn)).unwrap();
            assert_eq!(unchanged.image, before.image);
        }
    }
}
