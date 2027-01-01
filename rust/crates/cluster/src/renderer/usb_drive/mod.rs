//! The direct-USB driving screen in gear D (carrot `modern_usb.py`). The old
//! renderer keeps owning every input and every other screen.
mod hud;
mod path;

use super::{ClusterUiRenderer, Result};
use crate::{
    config::{
        CLUSTER_SCREEN_MODE_DEBUG_SYSTEM, CLUSTER_SCREEN_MODE_DEFAULT,
        CLUSTER_SCREEN_MODE_NAV_MODEL, CLUSTER_SCREEN_MODE_TRIP_REPORT,
    },
    models::ClusterUiState,
};
pub(super) use hud::{lead_text_color, Type};
use std::collections::BTreeSet;

/// Hangul the HUD faces carry besides ASCII (`CarrotHUD800.ttf`).
const HANGUL: &str = "시간주행거리평균속도최고자동가감급코너시스템월화수목금토일온메모리저장공간분초장치각조향정지출발상태대기정보요약제어디바이스설";

#[derive(Default)]
pub(super) struct UsbScreen {
    /// Set for a HUD on the comma's own USB port.
    pub enabled: bool,
    /// This frame is the driving screen.
    pub active: bool,
    pub ego_kph: f64,
    /// The 800 and 900 weight faces, with the glyphs of the first.
    pub faces: Option<[u32; 2]>,
    pub glyphs: BTreeSet<char>,
    pub tint: Option<path::PathTint>,
}

#[must_use]
pub(super) fn driving_screen(screen_mode: i64, state: &ClusterUiState) -> bool {
    state.onroad
        && matches!(
            state.gear_text.as_deref(),
            Some("D" | "1" | "2" | "3" | "4" | "5" | "6" | "7" | "8")
        )
        && matches!(
            screen_mode,
            CLUSTER_SCREEN_MODE_DEFAULT
                | CLUSTER_SCREEN_MODE_TRIP_REPORT
                | CLUSTER_SCREEN_MODE_DEBUG_SYSTEM
                | CLUSTER_SCREEN_MODE_NAV_MODEL
        )
}

impl ClusterUiRenderer {
    /// Shows the new driving screen in gear D. Call before `open`.
    pub fn enable_usb_drive(&mut self) {
        self.usb.enabled = true;
    }

    /// A missing face keeps the old screen.
    pub(super) fn load_usb_faces(&mut self) -> Result<()> {
        if !self.usb.enabled {
            return Ok(());
        }
        let fonts = self
            .root
            .join("openpilot/selfdrive/carrot/cluster/assets/fonts");
        let mut points: Vec<i32> = (32..127).chain([176, 178, 183]).collect();
        let heavy = fonts.join("CarrotHUD900.ttf");
        let regular = fonts.join("CarrotHUD800.ttf");
        if !heavy.is_file() || !regular.is_file() {
            return Ok(());
        }
        let backend = self.gfx.backend()?;
        let Ok(heavy) = backend.raw_font(&heavy, 160, &points) else {
            return Ok(());
        };
        let mut hangul: Vec<i32> = HANGUL.chars().map(|c| u32::from(c).cast_signed()).collect();
        hangul.sort_unstable();
        hangul.dedup();
        points.extend(hangul);
        let Ok(regular) = backend.raw_font(&regular, 64, &points) else {
            return Ok(());
        };
        self.usb.glyphs = points
            .iter()
            .filter_map(|point| char::from_u32(point.cast_unsigned()))
            .collect();
        self.usb.faces = Some([regular, heavy]);
        Ok(())
    }

    pub(super) fn usb_drive_select(&mut self, state: &ClusterUiState) {
        self.usb.active = self.usb.faces.is_some() && driving_screen(self.screen_mode, state);
        self.usb.ego_kph = state.speed_kph;
    }

    pub(super) fn usb_drive_frame(&mut self, state: &ClusterUiState, now: f64) {
        self.usb_drive_select(state);
        if self.usb.active {
            self.usb
                .tint
                .get_or_insert_with(path::PathTint::default)
                .update(state, now);
        } else {
            self.usb.tint = None;
        }
    }

    /// The HUD face for any text it can spell, on the driving screen.
    pub(super) fn usb_font(&self, text: &str) -> Option<u32> {
        let [regular, _] = self.usb.faces.filter(|_| self.usb.active)?;
        text.chars()
            .all(|c| self.usb.glyphs.contains(&c))
            .then_some(regular)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::{
        CLUSTER_SCREEN_MODE_DEBUG, CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
        CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT, CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
        CLUSTER_SCREEN_MODE_NAVI,
    };

    #[test]
    fn only_gear_d_in_the_source_screen_modes() {
        let mut state = ClusterUiState {
            onroad: true,
            gear_text: Some("D".into()),
            ..Default::default()
        };
        for mode in [
            CLUSTER_SCREEN_MODE_DEFAULT,
            CLUSTER_SCREEN_MODE_TRIP_REPORT,
            CLUSTER_SCREEN_MODE_DEBUG_SYSTEM,
            CLUSTER_SCREEN_MODE_NAV_MODEL,
        ] {
            assert!(driving_screen(mode, &state), "{mode}");
        }
        for mode in [
            CLUSTER_SCREEN_MODE_DEBUG,
            CLUSTER_SCREEN_MODE_NAVI,
            CLUSTER_SCREEN_MODE_DEBUG_GRAPH,
            CLUSTER_SCREEN_MODE_DEBUG_GRAPH_RIGHT,
            CLUSTER_SCREEN_MODE_FULLSCREEN_3D,
        ] {
            assert!(!driving_screen(mode, &state), "{mode}");
        }
        for gear in ["P", "R", "N", "S"] {
            state.gear_text = Some(gear.into());
            assert!(
                !driving_screen(CLUSTER_SCREEN_MODE_DEFAULT, &state),
                "{gear}"
            );
        }
        state.gear_text = Some("4".into());
        assert!(driving_screen(CLUSTER_SCREEN_MODE_DEFAULT, &state));
        state.onroad = false;
        assert!(!driving_screen(CLUSTER_SCREEN_MODE_DEFAULT, &state));
    }
}
