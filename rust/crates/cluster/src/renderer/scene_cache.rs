use crate::{
    config::ClusterTheme,
    models::ClusterUiState,
    scene::{ClusterScene, ProfileAdd, SceneBuilder, SceneStateKey},
};
use std::sync::Arc;

struct Entry {
    state: SceneStateKey,
    highlight: bool,
    /// Extra inputs of the USB driving screen's path, `None` on the old screen.
    usb: Option<[bool; 6]>,
    theme: ClusterTheme,
    scene: Arc<ClusterScene>,
}
#[derive(Default)]
pub(super) struct SceneCache {
    builder: SceneBuilder,
    entry: Option<Entry>,
}
impl SceneCache {
    pub fn get(
        &mut self,
        state: &ClusterUiState,
        highlight: bool,
        usb_drive: bool,
        theme: &ClusterTheme,
        profile: ProfileAdd<'_>,
    ) -> Arc<ClusterScene> {
        let usb = usb_drive.then(|| {
            [
                state.path_driving(),
                state.usb.brake_lights,
                state.usb.driver_override,
                state.active_lane_line.unwrap_or(false),
                state.left_signal,
                state.right_signal,
            ]
        });
        if let Some(entry) = self.entry.as_ref().filter(|entry| {
            entry.highlight == highlight
                && entry.usb == usb
                && entry.theme == *theme
                && entry.state.matches(state)
        }) {
            return Arc::clone(&entry.scene);
        }
        self.builder.usb_drive = usb_drive;
        let scene = Arc::new(self.builder.build(state, highlight, theme, profile));
        self.entry = Some(Entry {
            state: SceneStateKey::from_state(state),
            highlight,
            usb,
            theme: theme.clone(),
            scene: Arc::clone(&scene),
        });
        scene
    }
    pub fn clear(&mut self) {
        self.entry = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scene_is_reused_when_only_hud_data_changes() {
        let mut cache = SceneCache::default();
        let mut state = ClusterUiState::default();
        let theme = crate::config::light_theme();
        let original = cache.get(&state, false, false, &theme, None);
        state.network_address = Some("192.0.2.253".into());
        let next = cache.get(&state, false, false, &theme, None);
        assert!(Arc::ptr_eq(&original, &next));
    }
    #[test]
    fn scene_is_rebuilt_when_highlight_changes() {
        let mut cache = SceneCache::default();
        let state = ClusterUiState::default();
        let theme = crate::config::light_theme();
        let original = cache.get(&state, false, false, &theme, None);
        let next = cache.get(&state, true, false, &theme, None);
        assert!(!Arc::ptr_eq(&original, &next));
    }
}
