//! Apply the same filter before preview, local storage and upload. This is a
//! best-effort filter for unstructured console text, not permission to send it.
use serde_json::Value;

const REDACTED: &str = "[redacted]";
const SENSITIVE: &[&str] = &[
    "authorization",
    "bearer ",
    "password",
    "passwd",
    "passphrase",
    "token",
    "cookie",
    "secret",
    "api_key",
    "apikey",
    "api-key",
    "webhook",
    "ssh-",
    "private key",
    "dongleid",
    "dongle_id",
    "imei",
    "serial",
    "vin:",
    "vin=",
    "github_pat_",
    "ghp_",
    "http://",
    "https://",
    "sk.",
    "pk.",
];

pub(crate) fn masked(text: &str) -> String {
    let mut output = String::with_capacity(text.len());
    let mut private = false;
    for raw in text.split_inclusive('\n') {
        let line = raw.trim_end_matches(['\r', '\n']);
        let lower = line.to_ascii_lowercase();
        if lower.contains("-----begin ") && lower.contains("private key") {
            private = true;
        }
        if private {
            if lower.contains("-----end ") && lower.contains("private key") {
                private = false;
            }
            output.push_str(REDACTED);
        } else if line.contains(|c: char| c.is_control() && c != '\t') {
            output.push_str(REDACTED);
        } else {
            // Keep diagnostic context before a credential, never its value or a
            // second assignment later on the same line.
            let end = SENSITIVE.iter().filter_map(|key| lower.find(key)).min();
            let prefix = &line[..end.unwrap_or(line.len())];
            for word in prefix.split_inclusive(char::is_whitespace) {
                let value = word.trim_end();
                if private_field(value) {
                    output.push_str(REDACTED);
                    output.push_str(&word[value.len()..]);
                } else {
                    output.push_str(word);
                }
            }
            if end.is_some() {
                output.push_str(REDACTED);
            }
        }
        if raw.ends_with('\n') {
            output.push('\n');
        }
    }
    output
}

fn private_field(word: &str) -> bool {
    let mut digits = 0;
    let mut opaque = 0;
    for byte in word.bytes() {
        digits = if byte.is_ascii_digit() { digits + 1 } else { 0 };
        opaque = if byte.is_ascii_alphanumeric() || b"-_+/".contains(&byte) {
            opaque + 1
        } else {
            0
        };
        if digits >= 14 || opaque >= 32 {
            return true;
        }
    }
    word.contains('@')
        || word
            .split(|c: char| !c.is_ascii_hexdigit() && !matches!(c, '.' | ':'))
            .any(|part| {
                part.parse::<std::net::IpAddr>().is_ok()
                    || part.parse::<std::net::SocketAddr>().is_ok()
                    || (part.len() == 17 && part.split(':').count() == 6)
            })
}

pub(crate) fn egpu(mut report: Value) -> Value {
    let failure = &mut report["failure"];
    if let Some(fields) = failure.as_object_mut() {
        fields.remove("boot_id");
        fields.retain(|key, value| {
            if key == "worker" {
                let Some(worker) = value.as_object_mut() else {
                    return false;
                };
                worker.retain(|field, v| {
                    matches!(field.as_str(), "stage" | "status") && v.is_string()
                });
                for v in worker.values_mut() {
                    *v = Value::String(masked(v.as_str().unwrap_or_default()));
                }
                return !worker.is_empty();
            }
            if key != "pickle_sha256"
                && let Some(s) = value.as_str()
            {
                *value = Value::String(masked(s));
            }
            !value.is_object() && !value.is_array()
        });
    }
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_context_without_credentials_addresses_or_private_key_bodies() {
        let log = "load failed token=test-value\n192.0.2.1:8080 user@example.org\n-----BEGIN PRIVATE KEY-----\nfixture\n-----END PRIVATE KEY-----\n상태 정상\n";
        let safe = masked(log);
        assert!(safe.starts_with("load failed [redacted]"));
        assert!(safe.ends_with("상태 정상\n"));
        assert_eq!(safe.lines().count(), log.lines().count());
        for hidden in ["test-value", "192.0.2", "example", "fixture"] {
            assert!(!safe.contains(hidden));
        }
    }
}
