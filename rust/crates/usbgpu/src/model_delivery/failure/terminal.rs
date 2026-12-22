//! Source terminal exception grammar. Mentions earlier in a traceback never qualify.
// egpu_usb_wait.py VERIFIED_USB_RUNTIMES (carrot 0a3c6f2e7): these isolated
// Tinygrad runtimes latch the same USB error words. Unknown runtimes remain
// numerical failures.
const VERIFIED_USB_RUNTIMES: [&str; 5] = [
    "90970e01f2ba70d553294c0f9d5c6fe1678827f750705cab679a7b19b7bcb0b2",
    "c7c58622652231359ecea1a4253b63e157d002242bf596ede1b853f941f937ac",
    // Light Speed, Light Speed 2, Springbock.
    "cb9bf2cfa14746485f75b1dd89d8b7ab65011c10c8fc6c4aea4d41b45a47dc51",
    "96c6ecc92fe5085096cddb4a0683e10d5ed5c8693184af301cd5f21753acf2dd",
    "f0660608e381557aa51103b8cc4c3058826caac87da707f9c830a2bd6e3cd5bf",
];

fn terminal(detail: &str) -> &str {
    detail.trim_end().rsplit('\n').next().unwrap_or("")
}
fn runtime_terminal(detail: &str) -> &str {
    terminal(detail)
        .strip_prefix("RuntimeError: ")
        .unwrap_or(terminal(detail))
}
fn decimal(value: &str) -> bool {
    !value.is_empty() && value.bytes().all(|v| v.is_ascii_digit())
}

#[must_use]
pub fn gpu_bootloader_timeout(detail: &str, phase: &str) -> bool {
    initialization_timeout(
        detail,
        phase,
        "TimeoutError: BL not ready. Timed out after ",
    )
}

/// GPU TLB acknowledgement failure during initialization: not bad weights.
#[must_use]
pub fn gpu_mapping_timeout(detail: &str, phase: &str) -> bool {
    // "mm" is the wait for the multimedia hub, before the same request.
    ["", "mm "].into_iter().any(|hub| {
        let prefix = format!("TimeoutError: {hub}flush_tlb timeout. Timed out after ");
        initialization_timeout(detail, phase, &prefix)
    })
}

fn initialization_timeout(detail: &str, phase: &str, prefix: &str) -> bool {
    if !matches!(phase, "load" | "boot_validation") {
        return false;
    }
    let Some(tail) = terminal(detail).strip_prefix(prefix) else {
        return false;
    };
    let Some((ms, condition)) = tail.split_once(" ms, condition not met: ") else {
        return false;
    };
    let Some((actual, expected)) = condition.split_once(" != ") else {
        return false;
    };
    decimal(ms) && decimal(actual) && decimal(expected)
}

/// The GPU stopped answering PCIe requests through the USB bridge: tinygrad
/// reports Unsupported Request as "target might not be reachable". On the
/// IONIQ 9 (comma four) VRAM and MMIO reads both failed right after 640 MiB
/// of weights were written, i.e. the device dropped off, not a model defect.
/// Retried later instead of quarantining the model.
#[must_use]
pub fn gpu_unreachable(detail: &str) -> bool {
    let line = runtime_terminal(detail);
    line.starts_with("TLP completion status: Unsupported Request")
        || line.starts_with("TLP completion status: Completer Abort")
        || line.starts_with("TLP error after retries")
}

#[must_use]
pub fn gpu_worker_busy(detail: &str) -> bool {
    runtime_terminal(detail) == "previous eGPU worker is still exiting"
}

#[must_use]
pub fn gpu_transport_failure(detail: &str) -> bool {
    let lower = terminal(detail).to_ascii_lowercase();
    let line = lower.strip_prefix("runtimeerror: ").unwrap_or(&lower);
    let Some((operation, error)) = line.split_once(": ") else {
        return false;
    };
    let operation_matches = matches!(
        operation,
        "libusb_control_transfer"
            | "libusb_bulk_transfer"
            | "libusb_interrupt_transfer"
            | "libusb_open"
            | "libusb_claim_interface"
    ) || operation
        .strip_prefix("bulk out 0x")
        .or_else(|| operation.strip_prefix("bulk in 0x"))
        .and_then(|tail| tail.strip_suffix(" failed"))
        .is_some_and(|address| {
            !address.is_empty() && address.bytes().all(|v| v.is_ascii_hexdigit())
        });
    operation_matches
        && matches!(
            error,
            "no such device (it may have been disconnected)"
                | "input/output error"
                | "operation timed out"
                | "pipe error"
                | "resource busy"
                | "system call interrupted"
                | "system call interrupted (perhaps due to signal)"
        )
}

#[must_use]
pub fn gpu_usb_link_failure(detail: &str, runtime_sha256: &str) -> bool {
    if !VERIFIED_USB_RUNTIMES.contains(&runtime_sha256) {
        return false;
    }
    matches!(amd_error(detail), Some("-1" | "1"))
}

/// `AMD failed with <code>`, the latched USB error word.
fn amd_error(detail: &str) -> Option<&str> {
    let (device, code) = runtime_terminal(detail).split_once(" failed with ")?;
    (device == "AMD" || device.strip_prefix("AMD:").is_some_and(decimal)).then_some(code)
}

/// A latched USB timeout (-7) or device hang needs a new boot, not another
/// model: the rejection is lifted then, never by the live recovery loop.
#[must_use]
pub fn gpu_restart_failure(detail: &str, runtime_sha256: &str) -> bool {
    VERIFIED_USB_RUNTIMES.contains(&runtime_sha256)
        && (amd_error(detail) == Some("-7") || runtime_terminal(detail) == "Device hang detected")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn short_usb_errors_of_every_verified_runtime_are_not_model_defects() {
        // Every runtime the Python worker trusts is trusted here too.
        let python = include_str!("../../../../../../openpilot/selfdrive/modeld/egpu_usb_wait.py");
        let trusted: Vec<&str> = python
            .lines()
            .filter(|line| line.contains("RUNTIME_SHA = "))
            .filter_map(|line| line.split('\'').nth(1))
            .collect();
        assert!(trusted.len() >= 4);
        for runtime in trusted {
            assert!(gpu_usb_link_failure(
                "RuntimeError: AMD failed with -1",
                runtime
            ));
            assert!(gpu_usb_link_failure("AMD:0 failed with 1", runtime));
            assert!(!gpu_usb_link_failure("AMD failed with -7", runtime));
            assert!(gpu_restart_failure(
                "trace\nRuntimeError: AMD failed with -7",
                runtime
            ));
            assert!(gpu_restart_failure("Device hang detected", runtime));
            assert!(!gpu_restart_failure("AMD failed with -1", runtime));
        }
        assert!(!gpu_usb_link_failure("AMD failed with -1", "unknown"));
        assert!(!gpu_restart_failure("Device hang detected", "unknown"));
    }

    #[test]
    fn a_mapping_timeout_counts_only_while_the_gpu_starts() {
        let detail = "Traceback\nTimeoutError: flush_tlb timeout. Timed out after 1000 ms, condition not met: 0 != 1\n";
        assert!(gpu_mapping_timeout(detail, "load"));
        assert!(gpu_mapping_timeout(detail, "boot_validation"));
        assert!(!gpu_mapping_timeout(detail, "inference"));
        assert!(!gpu_mapping_timeout("flush_tlb timeout", "load"));
        assert!(!gpu_bootloader_timeout(detail, "load"));
        // The Rust worker's own waits (amd_bus.rs), as it reports them.
        for operation in ["flush_tlb timeout", "mm flush_tlb timeout"] {
            let error = |last| crate::Error::Timeout {
                operation: operation.into(),
                milliseconds: 10000,
                last,
                expected: 1,
            };
            let detail = crate::worker::diagnostic(&error(Some(0)));
            assert!(gpu_mapping_timeout(&detail, "load"), "{detail}");
        }
        assert!(!gpu_mapping_timeout(
            "TimeoutError: other flush_tlb timeout. Timed out after 1 ms, condition not met: 0 != 1",
            "load"
        ));
    }

    #[test]
    fn an_unreachable_gpu_is_not_a_model_defect() {
        // Worker output from the IONIQ 9 (comma four, Light Speed 2), 2026-11-20.
        let detail = "eGPU worker startup: bind_model\neGPU worker startup: prepare_runtime\n\
            usbgpu AMD finalization failed: TLP completion status: Unsupported Request: 0x10004b80\n\
            TLP completion status: Unsupported Request: 0x80298000c\n";
        assert!(gpu_unreachable(detail));
        assert!(gpu_unreachable(
            "TLP error after retries: ret_status=1, address=0x10000000"
        ));
        // Only the terminal line counts; a numerical failure stays a model failure.
        assert!(!gpu_unreachable(
            "TLP completion status: Unsupported Request: 0x1\nnon-finite model output"
        ));
    }
}
