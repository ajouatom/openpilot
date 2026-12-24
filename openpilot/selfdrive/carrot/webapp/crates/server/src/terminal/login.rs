//! The device's ordinary interactive login, the way the previous web terminal opened it.
//! Nothing here comes from a browser. The host fixes the folder and its own address.
use super::pty;
use std::{
    env,
    ffi::{OsStr, OsString},
    net::SocketAddr,
    path::Path,
    process::Command,
};

const SHELL: &str = "/bin/bash";
const USER: &str = "comma";
/// Greet like an SSH login, open the checkout and hand over to the login shell.
/// The browser always sends UTF-8, so the shell must not split letters into bytes.
/// Arguments: folder, this program, the listening origin.
const START: &str = r#"( run-parts /etc/update-motd.d 2>/dev/null || cat /run/motd.dynamic 2>/dev/null )
cd -- "$1" 2>/dev/null
[ "$(locale charmap 2>/dev/null)" = UTF-8 ] || { unset LC_ALL; export LC_CTYPE=C.UTF-8; }
export CARROT_WEB_BIN="$2" CARROT_WEB_ORIGIN="$3"
carrot() { "$CARROT_WEB_BIN" "$@"; }
export -f carrot
exec /bin/bash -il"#;

/// The web host may itself run inside tmux. Its own supervision must not reach the shell either.
fn keep(name: &OsStr) -> bool {
    let name = name.to_string_lossy();
    !matches!(&*name, "TMUX" | "TMUX_PANE") && !name.starts_with("CARROT_WEB_")
}

pub(super) fn command(
    folder: &Path,
    origin: SocketAddr,
    vars: impl Iterator<Item = (OsString, OsString)>,
    root: bool,
) -> Command {
    let program = env::current_exe().unwrap_or_else(|_| "carrot-web".into());
    let mut cmd;
    if root {
        // Never hand out a root shell. --session-command keeps this controlling terminal.
        cmd = pty::command(Path::new("/bin/su"));
        cmd.args(["--login", "--session-command", START, USER]);
    } else {
        cmd = pty::command(Path::new(SHELL));
        cmd.args(["-c", START]);
        cmd.envs(vars.filter(|(name, _)| keep(name)));
    }
    cmd.arg("carrot-terminal")
        .arg(folder)
        .arg(program)
        .arg(format!("http://{origin}"))
        .env("TERM", "xterm-256color")
        .env("COLORTERM", "truecolor");
    cmd
}

#[cfg(test)]
mod tests;
