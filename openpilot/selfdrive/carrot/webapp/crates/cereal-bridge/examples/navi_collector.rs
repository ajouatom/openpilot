//! The packaged collector's navigation mode, for the isolated browser test.
//! Its launcher ignores SIGUSR2 before starting this process.
fn main() -> std::io::Result<()> {
    cereal_bridge::run_navi_collector()
}
