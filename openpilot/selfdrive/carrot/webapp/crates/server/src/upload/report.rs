//! The text people paste into Discord when they ask for help with a drive.
use serde_json::Value;

/// The receiver files every batch in this folder. A link must use the same name.
fn folder(meta: &Value) -> String {
    let mut name = String::new();
    for c in meta["carName"].as_str().unwrap_or_default().chars() {
        if c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | ' ' | '-') {
            name.push(c);
        } else if !name.ends_with('_') {
            name.push('_');
        }
    }
    let name = name.trim_matches([' ', '.']);
    let name = if name.is_empty() { "none" } else { name };
    format!("{name} {}", meta["deviceId"].as_str().unwrap_or_default())
}

/// Segments of one drive without a gap open through a single link.
fn runs<'a>(uploaded: impl Iterator<Item = &'a str>) -> Vec<(&'a str, u32, u32)> {
    let mut parts: Vec<_> = uploaded
        .filter_map(|segment| segment.rsplit_once("--"))
        .filter_map(|(route, index)| Some((route, index.parse::<u32>().ok()?)))
        .collect();
    parts.sort_unstable();
    let mut runs: Vec<(&str, u32, u32)> = Vec::new();
    for (route, index) in parts {
        match runs.last_mut() {
            Some((last, _, end)) if *last == route && *end + 1 == index => *end = index,
            _ => runs.push((route, index, index)),
        }
    }
    runs.retain(|(_, first, last)| first < last);
    runs
}

pub(super) struct Report {
    /// The receiver.
    pub address: String,
    pub meta: Value,
    /// The device's own clock.
    pub time: String,
    /// In the order they were sent.
    pub results: Vec<(String, bool)>,
}

impl Report {
    /// `most` limits each list, for a message of limited length.
    pub(super) fn text(&self, most: usize) -> String {
        let field = |key: &str, missing| match self.meta[key].as_str() {
            Some(value) if !value.is_empty() => value,
            _ => missing,
        };
        let base = format!("{}/routes/{}", self.address, folder(&self.meta)).replace(' ', "%20");
        let commit = match field("commit", "") {
            "" => "unknown".to_owned(),
            hash => format!(
                "[{}](https://github.com/ajouatom/openpilot/commit/{hash})",
                hash.get(..9).unwrap_or(hash)
            ),
        };
        let mut lines = vec![
            "# Carrot Dashcam Upload".to_owned(),
            "### Upload".to_owned(),
            format!("- Time: {}", self.time),
            format!("- Path: {base}/"),
            "### Device".to_owned(),
            format!("- Car name: {}", field("carName", "none")),
            format!("- DongleId: {}", field("dongleId", "unknown")),
            format!("- Serial: {}", field("serial", "unknown")),
            format!("- Branch: {}", field("branch", "unknown")),
            format!("- Commit: {commit} ({})", field("commitDate", "unknown")),
        ];
        let names = |ok| {
            self.results
                .iter()
                .filter(move |result| result.1 == ok)
                .map(|result| result.0.as_str())
        };
        let runs = runs(names(true));
        if !runs.is_empty() {
            lines.push("### Open & Analyze".to_owned());
        }
        for (route, first, last) in runs.into_iter().take(most) {
            lines.push(format!(
                "- [Segments {first}–{last} ({} logs) · Web/Video/Tools]({base}/{route}--{first}:{})",
                last - first + 1,
                last + 1
            ));
        }
        lines.push("### Result".to_owned());
        let sent = names(true).map(|name| format!("- [{name} OK · Open]({base}/{name})"));
        let failed = names(false).map(|name| format!("- {name} FAILED"));
        lines.extend(sent.chain(failed).take(most));
        if self.results.len() > most {
            lines.push(format!("- ... +{} more", self.results.len() - most));
        }
        lines.join("\n")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const ROUTE: &str = "0000000f--fffffffffe";

    #[test]
    fn the_report_keeps_the_known_layout_and_links_to_the_receivers_folder() {
        let meta = json!({"deviceId": "TESTDEVICE01", "carName": "TEST CAR (HDA II)", "dongleId": "",
            "serial": "TESTDEVICE01", "branch": "trial", "commit": "0123456789abcdef",
            "commitDate": "2026-01-01 09:00:00"});
        // The newest segment is sent first.
        let results = [3, 1, 0, 2, 7].map(|index| (format!("{ROUTE}--{index}"), index != 2));
        let report = Report {
            address: "https://upload.invalid".into(),
            meta,
            time: "2026-01-02 10:00:00".into(),
            results: results.into(),
        };
        let base = "https://upload.invalid/routes/TEST%20CAR%20_HDA%20II_%20TESTDEVICE01";
        let open = |index| format!("- [{ROUTE}--{index} OK · Open]({base}/{ROUTE}--{index})");
        assert_eq!(
            report.text(usize::MAX).lines().collect::<Vec<_>>(),
            [
                "# Carrot Dashcam Upload",
                "### Upload",
                "- Time: 2026-01-02 10:00:00",
                &format!("- Path: {base}/"),
                "### Device",
                "- Car name: TEST CAR (HDA II)",
                "- DongleId: unknown",
                "- Serial: TESTDEVICE01",
                "- Branch: trial",
                "- Commit: [012345678](https://github.com/ajouatom/openpilot/commit/0123456789abcdef) (2026-01-01 09:00:00)",
                "### Open & Analyze",
                &format!("- [Segments 0–1 (2 logs) · Web/Video/Tools]({base}/{ROUTE}--0:2)"),
                "### Result",
                &open(3),
                &open(1),
                &open(0),
                &open(7),
                &format!("- {ROUTE}--2 FAILED"),
            ]
        );
        let short = report.text(2);
        assert!(short.ends_with(&format!("{}\n{}\n- ... +3 more", open(3), open(1))));
    }

    #[test]
    fn a_report_without_device_details_names_them_as_missing() {
        let segment = format!("{ROUTE}--0");
        let report = Report {
            address: "https://upload.invalid".into(),
            meta: json!({"deviceId": "TESTDEVICE01"}),
            time: String::new(),
            results: vec![(segment.clone(), false)],
        };
        let text = report.text(1);
        assert!(text.contains("- Path: https://upload.invalid/routes/none%20TESTDEVICE01/\n"));
        assert!(text.contains("- Car name: none\n"));
        assert!(text.contains("- Commit: unknown (unknown)\n"));
        assert!(!text.contains("### Open"));
        assert!(text.ends_with(&format!("### Result\n- {segment} FAILED")));
    }
}
