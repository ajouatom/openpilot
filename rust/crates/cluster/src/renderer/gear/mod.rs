//! Onroad P (parked) and R (reverse) cluster screens, carrot c8454993d
//! (`_ev6_draw_park_screen`, `_ev6_draw_reverse_screen`).
//!
//! Only onroad P/R select them; every other gear and offroad keep the normal
//! driving layout. The indicator status and alerts are still drawn on top.
//!
//! carrot gives the car models a Lambert + Blinn-Phong + fresnel shader. The
//! cluster backend draws models with raylib's default shader only, so the same
//! lighting is evaluated per vertex for the fixed sprite camera and written
//! into the vertex colours ([`vehicle::bake`]); the sprites are made once.
mod park;
mod reverse;
mod vehicle;
pub mod weather;

use super::{ClusterUiRenderer, Result};
use crate::models::ClusterUiState;
use openpilot_startup_ui::renderer::DynamicTexture;
use std::{path::Path, time::Instant};

const PARK_SCREEN_OFF_FLAG: &str = "/data/ev6_park_screen_off";
const REVERSE_SCREEN_OFF_FLAG: &str = "/data/ev6_reverse_screen_off";
const PARK_IMAGE_RETRY_S: f64 = 5.0;

pub(super) const DESIGN_WIDTH: f64 = 1920.0;
pub(super) const DESIGN_HEIGHT: f64 = 480.0;

/// `EV6_PARK_COLORS_LIGHT` / `EV6_PARK_COLORS_DARK`.
#[derive(Clone, Copy)]
pub(super) struct Palette {
    pub bg_top: [u8; 3],
    pub bg_bot: [u8; 3],
    pub text: [u8; 3],
    pub muted: [u8; 3],
    pub card: [u8; 3],
    pub line: [u8; 3],
    pub accent: [u8; 3],
}
pub(super) const LIGHT: Palette = Palette {
    bg_top: [246, 247, 249],
    bg_bot: [222, 225, 230],
    text: [28, 31, 36],
    muted: [118, 124, 133],
    card: [255, 255, 255],
    line: [214, 218, 224],
    accent: [0, 122, 255],
};
pub(super) const DARK: Palette = Palette {
    bg_top: [30, 33, 38],
    bg_bot: [10, 11, 13],
    text: [236, 238, 241],
    muted: [140, 146, 155],
    card: [30, 33, 38],
    line: [54, 58, 65],
    accent: [80, 160, 255],
};

/// A cropped car image and where its crop sat in the rendered frame.
pub(super) struct Sprite {
    pub texture: DynamicTexture,
    pub width: f64,
    pub height: f64,
    /// Crop origin and size in the frame it was rendered for (pixels).
    pub placement: (f64, f64, f64, f64),
}

struct Flag {
    path: &'static str,
    off: bool,
    checked: Option<Instant>,
}
impl Flag {
    const fn new(path: &'static str) -> Self {
        Self {
            path,
            off: false,
            checked: None,
        }
    }
    /// carrot checks the off-switch file at most once a second.
    fn off(&mut self) -> bool {
        let now = Instant::now();
        if self
            .checked
            .is_none_or(|checked| now.duration_since(checked).as_secs_f64() >= 1.0)
        {
            self.checked = Some(now);
            self.off = Path::new(self.path).exists();
        }
        self.off
    }
}

pub(super) struct GearScreens {
    park_flag: Flag,
    reverse_flag: Flag,
    /// Model sprite for the parked screen, keyed by model name.
    park_sprite: Option<(String, Option<Sprite>)>,
    park_retry: Option<Instant>,
    /// Reverse sprite keyed by model name and frame size.
    reverse_sprite: Option<((String, i32, i32), Option<Sprite>)>,
    /// `/data/ev6_park_car.png`: light and dark-shadow variants.
    photo: Option<[DynamicTexture; 2]>,
    photo_retry: Option<Instant>,
    /// Local clock offset from UTC when the host supplies it (phone HUD).
    pub utc_offset_seconds: Option<i32>,
}
impl Default for GearScreens {
    fn default() -> Self {
        Self {
            park_flag: Flag::new(PARK_SCREEN_OFF_FLAG),
            reverse_flag: Flag::new(REVERSE_SCREEN_OFF_FLAG),
            park_sprite: None,
            park_retry: None,
            reverse_sprite: None,
            photo: None,
            photo_retry: None,
            utc_offset_seconds: None,
        }
    }
}
impl GearScreens {
    /// `_close_park_textures`: GPU objects go with the window/context.
    pub fn close(&mut self) {
        self.park_sprite = None;
        self.park_retry = None;
        self.reverse_sprite = None;
        self.photo = None;
        self.photo_retry = None;
    }
}

fn gear_is(state: &ClusterUiState, gear: &str) -> bool {
    state.onroad
        && state
            .gear_text
            .as_deref()
            .is_some_and(|text| text.trim().eq_ignore_ascii_case(gear))
}

fn retry_due(retry: Option<Instant>) -> bool {
    retry.is_none_or(|retry| Instant::now() >= retry)
}

fn retry_later() -> Instant {
    Instant::now() + std::time::Duration::from_secs_f64(PARK_IMAGE_RETRY_S)
}

impl ClusterUiRenderer {
    pub(super) fn park_screen_active(&mut self, state: &ClusterUiState) -> bool {
        gear_is(state, "P") && !self.gear.park_flag.off()
    }
    pub(super) fn reverse_screen_active(&mut self, state: &ClusterUiState) -> bool {
        gear_is(state, "R") && !self.gear.reverse_flag.off()
    }

    /// Sets the local time offset used by the parked-screen clock.
    pub fn set_utc_offset(&mut self, seconds: Option<i32>) {
        self.gear.utc_offset_seconds = seconds;
    }

    /// `_prepare_trip_report_cache`'s P/R branch: builds the car sprites
    /// outside the frame target. Returns whether a P/R screen is active.
    pub(super) fn prepare_gear_screens(&mut self, state: &ClusterUiState) -> bool {
        let park = self.park_screen_active(state);
        let reverse = !park && self.reverse_screen_active(state);
        if !park && !reverse {
            return false;
        }
        let name = vehicle::ego_model_name(&state.car_fingerprint);
        if park {
            let outdated = self
                .gear
                .park_sprite
                .as_ref()
                .is_none_or(|(key, _)| key != name);
            if outdated && retry_due(self.gear.park_retry) {
                self.gear.park_retry = Some(retry_later());
                let sprite = self.render_vehicle_sprite(name, vehicle::View::Park);
                if sprite.is_some() {
                    self.gear.park_retry = None;
                }
                self.gear.park_sprite = Some((name.to_owned(), sprite));
            }
        } else {
            let key = (name.to_owned(), self.options.width, self.options.height);
            if self
                .gear
                .reverse_sprite
                .as_ref()
                .is_none_or(|(current, _)| *current != key)
            {
                // Failure keeps the key: no retry until the model or size changes.
                let sprite = self.render_vehicle_sprite(name, vehicle::View::Reverse);
                self.gear.reverse_sprite = Some((key, sprite));
            }
        }
        true
    }

    /// The P or R screen in place of the driving view; `false` when neither
    /// is active.
    /// # Errors
    /// Returns native drawing errors.
    pub(super) fn draw_gear_screen(&mut self, state: &ClusterUiState) -> Result<bool> {
        if self.park_screen_active(state) {
            self.draw_park_screen(state)?;
            return Ok(true);
        }
        if self.reverse_screen_active(state) {
            self.draw_reverse_screen(state)?;
            return Ok(true);
        }
        Ok(false)
    }

    fn palette(&self) -> Palette {
        if self.current_theme().is_dark {
            DARK
        } else {
            LIGHT
        }
    }

    fn korean(&self) -> bool {
        self.language == "ko"
    }
}
