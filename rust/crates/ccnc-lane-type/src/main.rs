fn main() -> std::process::ExitCode {
    if let Err(error) = openpilot_ccnc_lane_type::run() {
        eprintln!("ccnc_lane_type: {error}");
        return std::process::ExitCode::FAILURE;
    }
    std::process::ExitCode::SUCCESS
}
