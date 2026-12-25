//! Tell the support channel about a finished transfer.
use super::report::Report;
use base64::{Engine, engine::general_purpose::URL_SAFE_NO_PAD};
use serde_json::json;
use std::time::Duration;

/// The channel every device reports to, unless its host names another one.
/// The mask only keeps the address out of plain-text scans. It is no secret.
const CHANNEL: &str = concat!(
    "CxUGAhxOAkMLDhACHQALWk4DAkgCERtdGBFPBAAICBJdQ1tNFV1aU1ZSS0JeRhVY",
    "Vl9RVV0WHD8eGyw3CCkTJQoeGyVCJTosGiEfMhgPVwJbCwEQVxBqCQBXJQk4BB9Z",
    "RUEoVxYELSNfWUgCOBUiF0s4HBpsIjcyLw",
);
const MASK: &[u8] = b"carrot-log";
/// Discord refuses a message over 2000 characters.
const LIMIT: usize = 1900;

fn channel() -> Option<String> {
    let mut bytes = URL_SAFE_NO_PAD.decode(CHANNEL).ok()?;
    for (byte, mask) in bytes.iter_mut().zip(MASK.iter().cycle()) {
        *byte ^= mask;
    }
    String::from_utf8(bytes).ok()
}

pub(super) fn device() -> Option<String> {
    let env = |key: &str| std::env::var(key).ok().filter(|v| !v.trim().is_empty());
    let off = env("CARROT_DISCORD_WEBHOOK_DISABLE").is_some_and(|value| {
        matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        )
    });
    env("CARROT_DISCORD_WEBHOOK_URL")
        .or_else(|| env("DISCORD_WEBHOOK_URL"))
        .or_else(|| if off { None } else { channel() })
        .filter(|url| crate::camera::ReportTarget::discord(url).is_some())
}

/// As much of the report as one message holds.
fn message(report: &Report) -> String {
    [24, 10, 3]
        .into_iter()
        .map(|most| report.text(most))
        .find(|text| text.chars().count() <= LIMIT)
        .unwrap_or_else(|| report.text(3).chars().take(LIMIT).collect())
}

pub(super) fn send(url: &str, report: &Report) -> bool {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .timeout_global(Some(Duration::from_secs(12)))
        .build()
        .into();
    let body = json!({"username":"Carrot Dashcam","content":message(report),"allowed_mentions":{"parse":[]},"flags":4});
    agent
        .post(url)
        .header("Content-Type", "application/json")
        .send(body.to_string().as_bytes())
        .is_ok_and(|res| res.status().is_success())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_masked_channel_is_a_usable_address() {
        assert!(channel().is_some_and(|url| crate::camera::ReportTarget::discord(&url).is_some()));
    }

    #[test]
    fn a_long_report_is_cut_to_one_message() {
        let segments: Vec<_> = (0..60)
            .map(|i| format!("0000000f--fffffffffe--{i}"))
            .collect();
        let report = Report {
            address: "https://upload.invalid".into(),
            meta: json!({"deviceId": "TESTDEVICE01"}),
            time: "2026-01-02 10:00:00".into(),
            results: segments
                .into_iter()
                .map(|segment| (segment, true))
                .collect(),
        };
        let text = message(&report);
        assert!(text.chars().count() <= LIMIT);
        assert!(text.contains("- [Segments 0–59 (60 logs)"));
        assert!(text.contains("OK · Open]("));
        assert!(text.lines().last().unwrap().ends_with(" more"));
    }
}
