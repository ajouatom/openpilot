use std::fs;

use model::Device;

/// `system/hardware/tici/hardware.py`의 `get_device_type`
const MODEL: &str = "/sys/firmware/devicetree/base/model";

/// 지금 기기. 콤마 기기가 아니면 `None`.
pub fn device() -> Option<Device> {
    match name()?.as_str() {
        "tici" | "tizi" | "c3x" => Some(Device::C3),
        "mici" => Some(Device::C4),
        _ => None,
    }
}

/// `tici` C3, `tizi` C3X, `mici` C4
pub(crate) fn name() -> Option<String> {
    short_name(&fs::read(MODEL).ok()?).map(str::to_owned)
}

fn short_name(model: &[u8]) -> Option<&str> {
    let text = core::str::from_utf8(model).ok()?.trim_matches(['\0', '\n']);
    text.rsplit("comma ").next()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn takes_the_word_after_comma() {
        assert_eq!(short_name(b"comma tici\0"), Some("tici"));
        assert_eq!(short_name(b"Qualcomm SDM845 comma mici\0"), Some("mici"));
        assert_eq!(short_name(b"pc"), Some("pc"));
    }
}
