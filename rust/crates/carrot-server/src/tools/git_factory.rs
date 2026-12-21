use super::{
    context::{Context, Reply},
    runner::Failure,
};
use crate::Value;

pub(super) async fn fetch(context: &Context) -> Result<Reply, Failure> {
    context.progress("fetch branches from origin", 1, 2)?;
    let configured = context
        .git(&["remote", "set-branches", "origin", "*"], 15, false)
        .await?;
    if configured.code != 0 {
        return context.result(configured, None);
    }
    let fetched = context.native_fetch().await?;
    if fetched.code != 0 {
        return context.result(fetched, None);
    }
    context.progress("list origin branches", 2, 2)?;
    // Other branches are not fetched; list origin's from the server.
    let server = context.server_refs().await?;
    if server.code != 0 {
        context.append(&format!("{}\n", server.output))?;
        return context.result(server, None);
    }
    let branches: std::collections::BTreeSet<_> = server
        .output
        .lines()
        .filter_map(|line| line.strip_prefix("origin/"))
        .collect();
    let output = fetched.output;
    context.append(&output)?;
    Ok(Reply::ok(Value::object([
        ("ok", Value::Bool(true)),
        (
            "summary_vars",
            Value::object([("count", Value::integer(branches.len()))]),
        ),
        (
            "branches",
            Value::Array(branches.iter().map(|branch| Value::text(branch)).collect()),
        ),
        ("out", Value::text(&output)),
        (
            "summary_key",
            Value::text("git_result_reset_repo_fetch_done"),
        ),
    ])))
}
