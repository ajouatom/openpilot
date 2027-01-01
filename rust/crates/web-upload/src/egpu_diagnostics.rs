//! `common/egpu_diagnostics.py`: bounded, read-only eGPU evidence appended to a
//! captured tmux log. No model hashing, GPU start, reset or network probe.
use serde_json::{json, Map, Value};
use std::{
    fs,
    io::{Read, Seek, SeekFrom, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};

const LIMIT: u64 = 64 * 1024;
const MARKER: &str = "\n===== EGPU DIAGNOSTICS v1 =====\n";
const PARAM_KEYS: [&str; 8] = [
    "UsbGpuPresent",
    "UsbGpuHardwareSeen",
    "UsbGpuCompiled",
    "UsbGpuLoading",
    "UsbGpuActive",
    "UsbGpuStartupFailed",
    "GitCommit",
    "GitBranch",
];
const KERNEL: [&str; 7] = [
    "usb",
    "pcie",
    "xhci",
    "voltage",
    "unavailable",
    "permitted",
    "denied",
];

struct Paths<'a> {
    cache: PathBuf,
    params: &'a Path,
    usb: &'a Path,
    repository: &'a Path,
    update_log: &'a Path,
}

/// Appends the report to `tmux` and keeps a copy beside it. A capture without
/// it is still a capture, so every failure is silent.
pub fn append_report(tmux: &Path, repository: &Path) {
    let cache = std::env::var_os("CARROT_BIG_MODEL_DIR")
        .map_or_else(|| "/data/media/0/carrot/models".into(), PathBuf::from);
    append(
        tmux,
        &Paths {
            cache,
            params: Path::new("/data/params/d"),
            usb: Path::new("/sys/bus/usb/devices"),
            repository,
            update_log: Path::new("/tmp/big_model_update.log"),
        },
    );
}

fn append(tmux: &Path, paths: &Paths<'_>) {
    let mut report = collect(paths, tmux.parent().unwrap_or(Path::new(".")));
    redact_values(&mut report);
    let Ok(payload) = serde_json::to_string_pretty(&report) else {
        return;
    };
    if let Ok(mut file) = fs::OpenOptions::new().append(true).create(true).open(tmux) {
        let _ = file
            .write_all(format!("{MARKER}{payload}\n===== END EGPU DIAGNOSTICS =====\n").as_bytes());
    }
    let temporary = tmux.with_file_name(".egpu-diagnostics.tmp");
    if fs::write(&temporary, payload + "\n").is_ok() {
        let _ = fs::rename(&temporary, tmux.with_file_name("egpu_diagnostics.json"));
    }
}

fn read_text(path: &Path, limit: u64, tail: bool) -> String {
    let read = || -> std::io::Result<Vec<u8>> {
        let mut file = fs::File::open(path)?;
        if tail {
            let length = file.metadata()?.len();
            file.seek(SeekFrom::Start(length.saturating_sub(limit)))?;
        }
        let mut data = Vec::new();
        file.take(limit).read_to_end(&mut data)?;
        Ok(data)
    };
    match read() {
        Ok(data) => String::from_utf8_lossy(&data).into_owned(),
        Err(error) => format!("[unavailable: {:?}]", error.kind()),
    }
}

fn read_json(path: &Path) -> Value {
    serde_json::from_str::<Value>(&read_text(path, LIMIT, false))
        .ok()
        .filter(Value::is_object)
        .unwrap_or_else(|| json!({"read_error": "missing, unreadable, oversized or invalid JSON"}))
}

fn last(text: &str, count: usize) -> &str {
    let start = text
        .char_indices()
        .rev()
        .nth(count.saturating_sub(1))
        .map_or(0, |(index, _)| index);
    &text[start..]
}

/// The named scalar fields only.
fn select(value: &Value, keys: &[&str]) -> Value {
    Value::Object(
        keys.iter()
            .filter_map(|key| {
                let value = value.get(key)?;
                let value = match value {
                    Value::String(text) => Value::String(last(text, 8192).into()),
                    Value::Array(_) | Value::Object(_) => return None,
                    other => other.clone(),
                };
                Some(((*key).to_owned(), value))
            })
            .collect::<Map<_, _>>(),
    )
}

/// Output goes to a file, which bounds memory even for a large kernel ring.
fn command(scratch: &Path, argv: &[&str], cwd: Option<&Path>, keep: fn(&str) -> bool) -> String {
    let file = scratch.join(".egpu-command.tmp");
    let run = || -> std::io::Result<String> {
        let output = fs::File::create(&file)?;
        let mut command = Command::new(argv[0]);
        command
            .args(&argv[1..])
            .stdin(Stdio::null())
            .stdout(output.try_clone()?)
            .stderr(output);
        if let Some(cwd) = cwd {
            command.current_dir(cwd);
        }
        let mut child = command.spawn()?;
        let started = Instant::now();
        let status = loop {
            if let Some(status) = child.try_wait()? {
                break status;
            }
            if started.elapsed() > Duration::from_secs(2) {
                let _ = child.kill();
                let _ = child.wait();
                return Err(std::io::ErrorKind::TimedOut.into());
            }
            std::thread::sleep(Duration::from_millis(20));
        };
        // Filter the whole output first: camera and other traffic can bury the
        // USB lines beyond any raw tail.
        let bytes = fs::read(&file)?;
        let text = String::from_utf8_lossy(&bytes);
        let lines: Vec<&str> = text.lines().filter(|line| keep(line)).collect();
        let text = lines[lines.len().saturating_sub(200)..].join("\n");
        Ok(format!(
            "exit={}\n{}",
            status.code().unwrap_or(-1),
            last(&text, LIMIT as usize)
        ))
    };
    let result = run();
    let _ = fs::remove_file(&file);
    result.unwrap_or_else(|error| format!("[unavailable: {:?}]", error.kind()))
}

fn kernel_line(line: &str) -> bool {
    let line = line.to_ascii_lowercase();
    KERNEL.iter().any(|word| line.contains(word))
        || line.match_indices("over").any(|(index, _)| {
            let mut rest = line[index + 4..].chars();
            rest.as_str().starts_with("current")
                || (rest.next().is_some() && rest.as_str().starts_with("current"))
        })
}

fn lower_hex(text: &str, length: usize) -> bool {
    text.len() == length && text.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

fn file_size(path: &Path) -> Option<u64> {
    fs::metadata(path)
        .ok()
        .filter(fs::Metadata::is_file)
        .map(|m| m.len())
}

fn artifact(root: &Path, active_sha: &str) -> Value {
    let sha = root.file_name().and_then(|n| n.to_str()).unwrap_or("");
    let installed = read_json(&root.join("installed.json"));
    let runtime = installed["runtime_directory"].as_str().unwrap_or("");
    let safe = runtime
        .strip_prefix("runtime-")
        .is_some_and(|tail| lower_hex(tail, 16));
    let entry = if installed["format"] == "comma-generic-onnx" {
        "examples/openpilot/compile_warp.py"
    } else {
        "model_runtime.py"
    };
    let model = file_size(&root.join("model.pkl"));
    let failure = read_json(&root.join("last_failure.json"));
    let mut report = select(
        &failure,
        &[
            "time",
            "phase",
            "rejected",
            "pickle_sha256",
            "error",
            "boot_id",
            "read_error",
        ],
    );
    if failure["worker"].is_object() {
        report["worker"] = select(
            &failure["worker"],
            &[
                "pid",
                "stage",
                "frame",
                "stage_age_ms",
                "thread_cpu_seconds",
                "thread_id",
                "stat",
                "schedstat",
                "wchan",
            ],
        );
    }
    json!({
        "model_sha256": sha,
        "is_active": sha == active_sha,
        "model_exists": model.is_some(),
        "model_bytes": model,
        "pickle": select(&installed["pickle"], &["sha256", "size"]),
        "catalog": select(&installed, &["format", "gpu_arch", "runtime_directory", "read_error"]),
        "runtime_entry_exists": safe && root.join(runtime).join(entry).is_file(),
        "runtime_tinygrad_exists": safe && root.join(runtime).join("tinygrad/__init__.py").is_file(),
        "rejected": root.join("rejected").exists(),
        "rejected_hash": read_text(&root.join("rejected"), 128, false).trim(),
        "last_failure": report,
        "boot_validation_exists": root.join("boot_validation.json").is_file(),
    })
}

fn collect(paths: &Paths<'_>, scratch: &Path) -> Value {
    let cache = &paths.cache;
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0., |d| d.as_secs_f64());
    let uptime = read_text(Path::new("/proc/uptime"), 128, false);
    let git = |args: &[&str]| command(scratch, args, Some(paths.repository), |_| true);
    let state = read_json(&cache.join("state.json"));
    let active = &state["active"];
    let active_sha = active["sha256"].as_str().unwrap_or("");
    let mut report = json!({
        "schema_version": 1,
        "captured_unix": now,
        "captured_monotonic": uptime.split_whitespace().next().and_then(|v| v.parse::<f64>().ok()),
        "params": PARAM_KEYS.iter().map(|key| {
            let value = read_text(&paths.params.join(key), 256, false);
            ((*key).to_owned(), Value::from(value.trim()))
        }).collect::<Map<_, _>>(),
        "git_head": git(&["git", "rev-parse", "HEAD"]),
        "git_changed_files": git(&["git", "diff", "HEAD", "--name-only"]),
        "status": select(&read_json(&cache.join("status.json")), &["state", "detail", "error_code",
            "retry_count", "retry_in_seconds", "sha256", "downloaded_bytes", "total_bytes",
            "updated_at", "read_error"]),
    });
    report["active_model"] = if active.is_object() {
        select(active, &["model_id", "sha256", "filename", "size"])
    } else {
        state
            .get("read_error")
            .cloned()
            .unwrap_or_else(|| "no active model".into())
    };
    let filename = active["filename"].as_str().unwrap_or("");
    if lower_hex(active_sha, 64) && !filename.contains('/') {
        if let Some((stem, suffix @ ("onnx" | "pkl"))) = filename.rsplit_once('.') {
            let source = file_size(&cache.join(format!("{stem}-{}.{suffix}", &active_sha[..16])));
            report["active_source"] = json!({"exists": source.is_some(), "bytes": source,
                "expected_bytes": active["size"]});
        }
    }
    // Older artifacts too: the active state can be missing after a failed update.
    let mut roots: Vec<PathBuf> = fs::read_dir(cache.join("precompiled"))
        .into_iter()
        .flatten()
        .filter_map(|entry| Some(entry.ok()?.path()))
        .filter(|path| {
            path.is_dir()
                && path
                    .file_name()
                    .and_then(|n| n.to_str())
                    .is_some_and(|n| lower_hex(n, 64))
        })
        .collect();
    roots.sort();
    roots.sort_by_key(|path| path.file_name().and_then(|n| n.to_str()) != Some(active_sha));
    report["artifacts"] = roots
        .iter()
        .take(4)
        .map(|root| artifact(root, active_sha))
        .collect();
    let mut devices: Vec<PathBuf> = fs::read_dir(paths.usb)
        .into_iter()
        .flatten()
        .filter_map(|entry| Some(entry.ok()?.path()))
        .collect();
    devices.sort();
    report["usb_devices"] = devices
        .iter()
        .filter_map(|device| {
            let read = |name: &str| read_text(&device.join(name), 128, false).trim().to_owned();
            let (vendor, product) = (
                read("idVendor").to_lowercase(),
                read("idProduct").to_lowercase(),
            );
            matches!(
                (vendor.as_str(), product.as_str()),
                ("add1" | "3801", "0001")
            )
            .then(|| {
                let mut found = json!({"port": device.file_name().and_then(|n| n.to_str()),
                    "vendor": vendor, "product": product});
                for name in [
                    "speed",
                    "authorized",
                    "power/runtime_status",
                    "power/control",
                ] {
                    found[name] = read(name).into();
                }
                found
            })
        })
        .collect();
    let kernel = command(scratch, &["dmesg"], None, kernel_line);
    report["kernel_usb_tail"] = last(&kernel, 12000).into();
    let log = read_text(paths.update_log, LIMIT, true);
    let errors: Vec<&str> = log
        .lines()
        .filter(|line| {
            let line = line.to_ascii_lowercase();
            [
                "error",
                "failed",
                "unavailable",
                "reject",
                "precompiled",
                "certificate",
                "download",
            ]
            .iter()
            .any(|word| line.contains(word))
        })
        .collect();
    report["download_error_tail"] = last(&errors.join("\n"), 8000).into();
    report["limits"] =
        "No model hashing, GPU initialization, reset or network probe. Missing evidence does not prove hardware health.".into();
    report
}

/// Never include authorization material from exception strings or download logs.
fn redact(text: &str) -> String {
    text.lines()
        .map(|line| {
            let lower = line.to_ascii_lowercase();
            if ["token", "password", "authorization", "cookie", "secret"]
                .iter()
                .any(|word| lower.contains(word))
            {
                return "[credential line omitted]".to_owned();
            }
            let mut out = String::new();
            let mut rest = line;
            while let Some(start) = ["http://", "https://"]
                .iter()
                .filter_map(|scheme| rest.find(scheme))
                .min()
            {
                out.push_str(&rest[..start]);
                out.push_str("[URL omitted]");
                let url = &rest[start..];
                let end = url
                    .find(|c: char| c.is_whitespace() || "\"'<>".contains(c))
                    .unwrap_or(url.len());
                rest = &url[end..];
            }
            out + rest
        })
        .collect::<Vec<_>>()
        .join("\n")
}

fn redact_values(value: &mut Value) {
    match value {
        Value::String(text) => *text = redact(text),
        Value::Array(values) => values.iter_mut().for_each(redact_values),
        Value::Object(values) => values.values_mut().for_each(redact_values),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn secrets_and_addresses_leave_the_report_and_kernel_lines_are_chosen() {
        assert_eq!(
            redact("get https://a.b/c?x=1 failed\nAuthorization: Bearer x\nok"),
            "get [URL omitted] failed\n[credential line omitted]\nok"
        );
        for line in [
            "usb 2-1: new device",
            "Over-current change",
            "PCIe link down",
        ] {
            assert!(kernel_line(line), "{line}");
        }
        assert!(!kernel_line("camera frame drop, overheating"));
    }

    #[test]
    fn a_capture_gets_the_artifacts_and_usb_devices() {
        let root = tempfile::tempdir().unwrap();
        let root = root.path();
        let sha = "a".repeat(64);
        let artifact = root.join("cache/precompiled").join(&sha);
        fs::create_dir_all(&artifact).unwrap();
        fs::write(artifact.join("rejected"), "p\n").unwrap();
        fs::write(
            root.join("cache/state.json"),
            json!({"active":{"sha256":sha,"filename":"m.onnx","size":3}}).to_string(),
        )
        .unwrap();
        fs::create_dir_all(root.join("usb/2-1")).unwrap();
        fs::write(root.join("usb/2-1/idVendor"), "ADD1\n").unwrap();
        fs::write(root.join("usb/2-1/idProduct"), "0001\n").unwrap();
        let tmux = root.join("tmux.log");
        fs::write(&tmux, "screen\n").unwrap();
        append(
            &tmux,
            &Paths {
                cache: root.join("cache"),
                params: &root.join("params"),
                usb: &root.join("usb"),
                repository: root,
                update_log: &root.join("update.log"),
            },
        );
        let text = fs::read_to_string(&tmux).unwrap();
        assert!(text.starts_with(&format!("screen\n{MARKER}{{")), "{text}");
        let report: Value =
            serde_json::from_str(&fs::read_to_string(root.join("egpu_diagnostics.json")).unwrap())
                .unwrap();
        assert_eq!(report["artifacts"][0]["rejected_hash"], "p");
        assert_eq!(report["artifacts"][0]["is_active"], true);
        assert_eq!(report["active_source"]["exists"], false);
        assert_eq!(report["usb_devices"][0]["vendor"], "add1");
    }
}
