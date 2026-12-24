/// `struct drm_mode_modeinfo`
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mode {
    pub clock: u32,
    pub width: u16,
    pub hsync_start: u16,
    pub hsync_end: u16,
    pub htotal: u16,
    pub hskew: u16,
    pub height: u16,
    pub vsync_start: u16,
    pub vsync_end: u16,
    pub vtotal: u16,
    pub vscan: u16,
    pub refresh: u32,
    pub flags: u32,
    pub kind: u32,
    pub name: [u8; 32],
}

/// 켜져 있는 모드를 그대로 쓰고, 꺼져 있으면 raylib 처럼 첫 모드를 쓴다.
pub fn choose(lit: Option<Mode>, offered: &[Mode]) -> Option<Mode> {
    lit.or_else(|| offered.first().copied()).filter(|mode| mode.width > 0 && mode.height > 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_lit_panel_keeps_its_mode() {
        let mode = |width, height| Mode { width, height, ..Mode::default() };
        assert_eq!(choose(Some(mode(1080, 2160)), &[mode(240, 536)]), Some(mode(1080, 2160)));
        assert_eq!(choose(None, &[mode(240, 536), mode(1, 1)]), Some(mode(240, 536)));
        assert_eq!(choose(None, &[]), None);
        assert_eq!(choose(None, &[mode(0, 536)]), None);
    }
}
