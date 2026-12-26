mod drive;
mod storage;
#[cfg(test)]
mod tests;

use crate::ReadError;
use serde_json::{Map, Value};

/// An immutable view. Unknown or private fields are never returned to a caller.
pub struct WebSettings(Map<String, Value>);

/// The choices of a remote support session, under the names of the previous web.
const SUPPORT: [(&str, &str, &[&str]); 3] = [
    (
        "support_permission_mode",
        "approve_each",
        &["approve_each", "allow_all"],
    ),
    ("support_ttl_seconds", "1800", &["900", "1800", "3600"]),
    (
        "support_command_timeout_seconds",
        "30",
        &["15", "30", "60", "120"],
    ),
];
const REBOOT_MODES: &[&str] = &["off", "park", "disengaged"];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UploadKey {
    WebUploadUrl,
    TossUploadUrl,
}

/// Stored configuration only. No Debug/Serialize implementation or network access.
pub struct UploadUrl<'a> {
    pub key: UploadKey,
    pub value: &'a str,
}

impl WebSettings {
    /// Return only public preferences. Normalize stored pane pairs together,
    /// since the legacy catalog allows each content type only once.
    pub fn preferences(&self) -> Result<Map<String, Value>, ReadError> {
        let mut values = self.preference_fields()?;
        drive::resolve_duplicates(&mut values);
        Ok(values)
    }

    fn preference_fields(&self) -> Result<Map<String, Value>, ReadError> {
        let language = match self.language() {
            Err(ReadError::MissingKey) => "",
            result => result?,
        };
        let mut values = Map::from_iter([
            ("web_language".into(), language.into()),
            (
                "web_sound_enabled".into(),
                self.boolean("web_sound_enabled")?.into(),
            ),
            ("web_sound_volume".into(), self.volume()?.into()),
            (
                "vision_display_mode".into(),
                self.choice("vision_display_mode", &["normal", "fit", "crop"])?
                    .into(),
            ),
            (
                "replay_hud_visible".into(),
                self.boolean("replay_hud_visible")?.into(),
            ),
            (
                "replay_insights_tab".into(),
                self.choice(
                    "replay_insights_tab",
                    &["events", "graphs", "sensors", "advanced"],
                )?
                .into(),
            ),
            (
                "drive_hud_visible".into(),
                self.boolean_or("drive_hud_visible", true)?.into(),
            ),
        ]);
        for (key, default, choices) in SUPPORT {
            let value = if self.0.contains_key(key) {
                self.choice(key, choices)?
            } else {
                default.to_owned()
            };
            values.insert(key.into(), value.into());
        }
        self.add_layout_fields(&mut values);
        Ok(values)
    }

    /// This policy has its own capability and cannot be changed via preferences.
    pub fn update_policy(&self) -> Result<Map<String, Value>, ReadError> {
        Ok(Map::from_iter([
            (
                "auto_update_git_pull".into(),
                self.boolean("auto_update_git_pull")?.into(),
            ),
            (
                "auto_update_reboot".into(),
                self.choice("auto_update_reboot", REBOOT_MODES)?.into(),
            ),
        ]))
    }

    fn valid_policy_value(key: &str, value: &Value) -> bool {
        match key {
            "auto_update_git_pull" => value.is_boolean(),
            "auto_update_reboot" => value
                .as_str()
                .is_some_and(|mode| REBOOT_MODES.contains(&mode)),
            _ => false,
        }
    }

    // Older files may contain noncanonical spellings. New writes must already
    // be canonical, so coercion can never silently change a request.
    fn validate_patch(patch: &Map<String, Value>) -> Result<(), ReadError> {
        let normalized = Self(patch.clone())
            .preference_fields()
            .map_err(|_| ReadError::InvalidPatch)?;
        if patch.is_empty()
            || patch
                .iter()
                .any(|(key, value)| normalized.get(key) != Some(value))
        {
            return Err(ReadError::InvalidPatch);
        }
        drive::validate_pairs(patch)
    }

    fn boolean(&self, key: &str) -> Result<bool, ReadError> {
        self.boolean_or(key, false)
    }

    fn boolean_or(&self, key: &str, default: bool) -> Result<bool, ReadError> {
        match self.0.get(key) {
            None => Ok(default),
            Some(Value::Bool(value)) => Ok(*value),
            Some(Value::String(value)) => match value.trim().to_ascii_lowercase().as_str() {
                "1" | "true" | "yes" | "on" => Ok(true),
                "" | "0" | "false" | "no" | "off" => Ok(false),
                _ => Err(ReadError::Malformed),
            },
            Some(value) => match value.as_u64() {
                Some(0) => Ok(false),
                Some(1) => Ok(true),
                _ => Err(ReadError::Malformed),
            },
        }
    }

    fn volume(&self) -> Result<String, ReadError> {
        let volume = match self.0.get("web_sound_volume") {
            None => Some(1.0),
            Some(Value::String(text)) => text.trim().parse::<f64>().ok(),
            Some(number) => number.as_f64(),
        }
        .filter(|n| n.is_finite())
        .ok_or(ReadError::Malformed)?;
        Ok(format!("{:.2}", volume.clamp(0.0, 1.0).abs()))
    }

    fn choice(&self, key: &str, choices: &[&str]) -> Result<String, ReadError> {
        let Some(value) = self.0.get(key) else {
            return Ok(choices[0].into());
        };
        let value = value
            .as_str()
            .ok_or(ReadError::Malformed)?
            .trim()
            .to_ascii_lowercase();
        choices
            .contains(&value.as_str())
            .then_some(value)
            .ok_or(ReadError::Malformed)
    }

    /// Preserve the distinction between an absent field and the default empty language.
    pub fn language(&self) -> Result<&'static str, ReadError> {
        let language = self.0.get("web_language").ok_or(ReadError::MissingKey)?;
        let text = language.as_str().ok_or(ReadError::Malformed)?;
        match text.trim().to_ascii_lowercase().as_str() {
            "" => Ok(""),
            "main_ko" => Ok("ko"),
            "main_en" => Ok("en"),
            "main_zh-chs" | "main_zh-cht" => Ok("zh"),
            other => ["ko", "en", "zh"]
                .into_iter()
                .find(|code| other.starts_with(*code))
                .ok_or(ReadError::Malformed),
        }
    }

    /// Match web_settings.py key precedence. Do not mask a corrupt current field
    /// with the alias, a migrated default, or an environment override.
    pub fn upload_url(&self) -> Result<UploadUrl<'_>, ReadError> {
        let (key, raw) = match self.0.get("web_upload_url") {
            Some(value) => (UploadKey::WebUploadUrl, value),
            None => (
                UploadKey::TossUploadUrl,
                self.0.get("toss_upload_url").ok_or(ReadError::MissingKey)?,
            ),
        };
        let value = raw
            .as_str()
            .ok_or(ReadError::Malformed)?
            .trim()
            .trim_end_matches('/');
        if !value.starts_with("https://") && !value.starts_with("http://") {
            return Err(ReadError::Malformed);
        }
        Ok(UploadUrl { key, value })
    }
}
