//! The old web badge and Android VoiceWelcome share a URL, but only the web
//! client requests explicit comparisons. Never infer freshness from local refs.
use carrot_platform::{StateFile, StateFiles};
use carrot_protocol::{
    ErrorCode,
    update::{UpdateReport, UpdateState},
};
use serde_json::{Value, json};
use std::path::Path;

pub(in crate::http) fn component(raw: &str) -> Option<String> {
    let mut bytes = raw.bytes();
    let mut value = Vec::new();
    while let Some(byte) = bytes.next() {
        value.push(match byte {
            b'+' => b' ',
            b'%' => {
                let high = char::from(bytes.next()?).to_digit(16)?;
                let low = char::from(bytes.next()?).to_digit(16)?;
                (high * 16 + low) as u8
            }
            other => other,
        });
    }
    String::from_utf8(value).ok()
}

pub(super) fn refresh(query: Option<&str>) -> bool {
    // aiohttp's query.get uses the first occurrence of each alias.
    ["force", "refresh"].iter().any(|name| {
        query
            .unwrap_or_default()
            .split('&')
            .find_map(|field| {
                let (key, value) = field.split_once('=').unwrap_or((field, ""));
                (component(key).as_deref() == Some(*name)).then_some(value)
            })
            .and_then(component)
            .is_some_and(|value| {
                matches!(
                    value.trim().to_ascii_lowercase().as_str(),
                    "1" | "true" | "yes"
                )
            })
    })
}

fn auto_update(root: &Path) -> Option<Value> {
    let bytes = StateFiles::read_only(root)
        .ok()?
        .read(StateFile::Git)
        .ok()??;
    let saved: Value = serde_json::from_slice(&bytes).ok()?;
    let event = saved.get("auto_update")?.as_object()?;
    // Do not forward Git stderr (it can contain the remote URL), history,
    // or unrelated settings. The old toast falls back to error_code.
    let mut result = json!({});
    for (key, value) in event {
        let valid = match key.as_str() {
            "status" | "event_id" | "error_code" | "reboot_mode" => {
                value.as_str().is_some_and(|s| {
                    s.len() <= 128
                        && s.bytes()
                            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
                })
            }
            "old_head" | "new_head" | "target_head" | "reboot_requested_head" => value
                .as_str()
                .is_some_and(|s| s.len() <= 64 && s.bytes().all(|b| b.is_ascii_hexdigit())),
            "updated_at" | "attempted_at" => value.is_u64(),
            "reset_rc" | "pull_rc" => value.is_null() || value.is_i64(),
            _ => false,
        };
        if valid {
            result[key] = value.clone();
        }
    }
    Some(result)
}

pub(super) fn status(report: Result<UpdateReport, ErrorCode>, root: Option<&Path>) -> Value {
    let auto_update = root.and_then(auto_update).unwrap_or_else(|| json!({}));
    let report = match report {
        Ok(report) => report,
        Err(code) => {
            let (state, error) = if code == ErrorCode::Conflict {
                ("busy", "Git checkout changed during comparison")
            } else {
                ("error", "Git status unavailable")
            };
            return json!({
                "ok": true, "available": false, "state": state, "error": error,
                "ahead": 0, "behind": 0, "branch": "", "upstream": "",
                "checked_at": null, "auto_update": auto_update,
            });
        }
    };
    let upstream = report.upstream.as_deref().unwrap_or_default();
    let (remote, remote_branch) = upstream.split_once('/').unwrap_or_default();
    let target = report.target.as_deref().unwrap_or_default();
    let (state, error) = match report.state {
        UpdateState::Offline => ("fetch_error", "Remote check failed"),
        UpdateState::Detached | UpdateState::NoUpstream => ("no_upstream", "no upstream branch"),
        UpdateState::Incomplete => ("error", "Incomplete Git history"),
        _ if report.checked_at.is_none() => ("unavailable", "No recent remote check"),
        UpdateState::Diverged => ("diverged", "Git branches have diverged"),
        UpdateState::Available
            if report.ahead_count != Some(0)
                || !matches!(report.pending_count, Some(1..))
                || target.is_empty()
                || target == report.head =>
        {
            ("error", "Unverified Git target")
        }
        _ => ("ok", ""),
    };
    json!({
        "ok": true, "state": state, "available": state == "ok",
        "ahead": report.ahead_count.unwrap_or_default(),
        "behind": report.pending_count.unwrap_or_default(),
        "branch": report.branch.unwrap_or_default(), "head": report.head, "target_head": target,
        "upstream": upstream, "remote": remote, "remote_branch": remote_branch,
        "checked_at": report.checked_at, "error": error, "auto_update": auto_update,
    })
}
