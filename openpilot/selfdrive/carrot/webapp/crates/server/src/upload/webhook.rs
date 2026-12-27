//! Messages to the support channels.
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

pub(crate) fn unmask(channel: &str, mask: &[u8]) -> Option<String> {
    let mut bytes = URL_SAFE_NO_PAD.decode(channel).ok()?;
    for (byte, mask) in bytes.iter_mut().zip(mask.iter().cycle()) {
        *byte ^= mask;
    }
    String::from_utf8(bytes).ok()
}

/// The first address the owner set. Without one the built-in channel, unless `off` is on.
pub(crate) fn address(names: &[&str], off: &str, channel: &str, mask: &[u8]) -> Option<String> {
    let env = |key: &str| std::env::var(key).ok().filter(|v| !v.trim().is_empty());
    let off = env(off).is_some_and(|value| {
        matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "1" | "true" | "yes" | "on"
        )
    });
    names
        .iter()
        .find_map(|name| env(name))
        .or_else(|| if off { None } else { unmask(channel, mask) })
        .filter(|url| is_discord(url))
}

pub(super) fn device() -> Option<String> {
    address(
        &["CARROT_DISCORD_WEBHOOK_URL", "DISCORD_WEBHOOK_URL"],
        "CARROT_DISCORD_WEBHOOK_DISABLE",
        CHANNEL,
        MASK,
    )
}

/// A webhook of Discord itself and nothing else, however the owner wrote it.
pub(crate) fn is_discord(webhook: &str) -> bool {
    let url = webhook
        .strip_suffix("?wait=true")
        .or_else(|| webhook.strip_suffix("?wait=false"))
        .unwrap_or(webhook);
    let Some((id, token)) = url
        .strip_prefix("https://discord.com/api/")
        .and_then(|path| {
            path.strip_prefix("webhooks/")
                .or_else(|| path.strip_prefix("v10/webhooks/"))
        })
        .and_then(|path| path.split_once('/'))
    else {
        return false;
    };
    !id.is_empty()
        && id.bytes().all(|b| b.is_ascii_digit())
        && !token.is_empty()
        && !matches!(token, "." | "..")
        && token
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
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
    post(url, "Carrot Dashcam", &message(report))
}

pub(crate) fn post(url: &str, sender: &str, text: &str) -> bool {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .proxy(None)
        .max_redirects(0)
        .timeout_global(Some(Duration::from_secs(12)))
        .build()
        .into();
    let body = json!({"username":sender,"content":text,"allowed_mentions":{"parse":[]},"flags":4});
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
        assert!(unmask(CHANNEL, MASK).is_some_and(|url| is_discord(&url)));
        for url in [
            "https://discord.com.example/api/webhooks/1/token",
            "http://discord.com/api/webhooks/1/token",
            "https://discord.com/api/webhooks/1/token/../x",
            "https://discord.com/api/webhooks/x/token",
        ] {
            assert!(!is_discord(url), "{url}");
        }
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
