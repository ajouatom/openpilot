use super::{
    admission::Counter,
    config::Config,
    context::{Context, Reply},
    dispatch,
    jobs::Store,
    policy::Action,
    runner::{Failure, Runner},
};
use crate::{json_fields::set, Error, Value};
use std::sync::{Arc, Mutex};
use tokio::{
    sync::{oneshot, watch},
    task::JoinHandle,
};

/// Asked right before a job does anything; an error ends it unstarted.
pub type Guard = Box<dyn Fn() -> Result<(), String> + Send>;

pub struct Service {
    pub jobs: Arc<Store>,
    pub config: Arc<Config>,
    pub(super) storage: super::storage::Cache,
    tasks: Mutex<Vec<JoinHandle<()>>>,
    stop: watch::Sender<bool>,
    count: Arc<Counter>,
}
impl Service {
    pub fn new(config: Config) -> Arc<Self> {
        let (stop, _) = watch::channel(false);
        Arc::new(Self {
            jobs: Store::new(config.paths.history.clone()),
            config: Arc::new(config),
            storage: Default::default(),
            tasks: Mutex::new(Vec::new()),
            stop,
            count: Counter::new(),
        })
    }
    fn context(&self, id: Option<String>) -> Context {
        Context {
            config: Arc::clone(&self.config),
            jobs: Arc::clone(&self.jobs),
            id,
            runner: Runner {
                repository: self.config.paths.repository.clone(),
                launcher: self.config.paths.launcher.clone(),
                lock: None,
                stopped: self.stop.subscribe(),
            },
        }
    }
    pub fn start(self: &Arc<Self>, body: Value, guard: Option<Guard>) -> Result<Reply, Error> {
        if let Err(value) = Action::parse(body.get("action")) {
            return Ok(Reply { status: 400, value });
        }
        let _admission = self.count.admit()?;
        let action = body.get("action").py_string()?;
        let id = self.jobs.create(action, body.clone(), None)?;
        let context = self.context(Some(id.clone()));
        self.register(tokio::spawn(async move {
            execute(context, body, guard).await;
        }))?;
        Ok(Reply::ok(Value::object([
            ("ok", Value::Bool(true)),
            ("job_id", Value::text(&id)),
            ("status", Value::text("running")),
        ])))
    }
    pub async fn sync(self: &Arc<Self>, body: Value) -> Result<Reply, Error> {
        let admission = self.count.admit()?;
        let context = self.context(None);
        let (reply, response) = oneshot::channel();
        self.register(tokio::spawn(async move {
            let _owned = admission;
            let result = execute(context, body, None).await;
            let _sent = reply.send(result);
        }))?;
        response
            .await
            .map_err(|_| Error::Source("Tools service unavailable".into()))
    }
    fn register(&self, task: JoinHandle<()>) -> Result<(), Error> {
        let mut tasks = self
            .tasks
            .lock()
            .map_err(|_| Error::Source("Tools owner poisoned".into()))?;
        tasks.retain(|task| !task.is_finished());
        tasks.push(task);
        Ok(())
    }
    pub fn quiesce(&self) {
        self.count.quiesce();
    }
    pub fn is_idle(&self) -> bool {
        self.count.idle()
    }
    pub fn changed(&self) -> watch::Receiver<()> {
        self.count.changed()
    }
    pub fn force(&self) {
        self.quiesce();
        self.stop.send_replace(true);
    }
    pub async fn shutdown(&self) -> Result<(), Error> {
        self.force();
        let tasks = std::mem::take(
            &mut *self
                .tasks
                .lock()
                .map_err(|_| Error::Source("Tools owner poisoned".into()))?,
        );
        let mut failure = None;
        for task in tasks {
            if let Err(error) = task.await {
                failure.get_or_insert_with(|| Error::Source(error.to_string()));
            }
        }
        match failure {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }
}
impl Drop for Service {
    fn drop(&mut self) {
        self.force();
        if let Ok(tasks) = self.tasks.get_mut() {
            for task in tasks {
                task.abort();
            }
        }
    }
}
async fn execute(mut context: Context, body: Value, guard: Option<Guard>) -> Reply {
    let result = dispatch::run(&mut context, &body, guard).await;
    let reply = match result {
        Ok(reply) => reply,
        Err(Failure::Cancelled) => return Reply::error(503, "Tools operation cancelled"),
        Err(Failure::Timeout) => {
            let mut reply = Reply::error(if context.streaming() { 200 } else { 504 }, "timeout");
            if context.streaming() {
                if let Err(error) = set(&mut reply.value, "error_code", Value::text("CMD_TIMEOUT"))
                {
                    eprintln!("Tools timeout: {error}");
                }
            }
            reply
        }
        Err(Failure::Boundary(error)) => {
            if let Err(log) = context.append(&format!("\nTools action failed: {error}\n")) {
                eprintln!("Tools log: {log}");
            }
            Reply::error(500, &error.to_string())
        }
    };
    if let Some(id) = &context.id {
        let running = context
            .jobs
            .get(id)
            .ok()
            .flatten()
            .is_some_and(|job| job.get("status").text_eq("running"));
        if running {
            if let Err(error) =
                context
                    .jobs
                    .finish(id, reply.value.get("ok").truth(), reply.value.clone())
            {
                eprintln!("Tools job finish: {error}");
            }
        }
    }
    reply
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tools::config::Paths;

    /// A voice job was confirmed at a standstill; the car leaves, or the
    /// permission is taken back, before the job starts.
    #[tokio::test]
    async fn a_guarded_job_asks_again_before_it_does_anything() {
        let root = tempfile::tempdir().unwrap();
        let at = |name: &str| root.path().join(name);
        let service = Service::new(Config {
            paths: Paths {
                repository: at("repo"),
                lock: at("lock"),
                launcher: at("launcher"),
                videos: at("videos"),
                logs: at("logs"),
                carrot: at("carrot"),
                calibration: [at("cal1"), at("cal2")],
                tmux_log: at("tmux"),
                backup: at("backup"),
                history: at("history.json"),
            },
            params: None,
            git_status: None,
            auto_update: None,
        });
        std::fs::create_dir(at("videos")).unwrap();
        let video = at("videos").join("a.mp4");
        std::fs::write(&video, b"x").unwrap();
        let body = || Value::object([("action", Value::text("delete_all_videos"))]);
        let status = |reply: Reply| {
            let id = reply.value.get("job_id").string().unwrap();
            let service = Arc::clone(&service);
            async move {
                loop {
                    let job = service.jobs.get(&id).unwrap().unwrap();
                    if !job.get("status").text_eq("running") {
                        return job;
                    }
                    tokio::task::yield_now().await;
                }
            }
        };
        let moving: Guard = Box::new(|| Err("the car moves".into()));
        let job = status(service.start(body(), Some(moving)).unwrap()).await;
        assert!(job.get("status").text_eq("failed"));
        assert!(job.get("log").string().unwrap().contains("the car moves"));
        assert!(video.is_file(), "nothing was deleted");
        let standing: Guard = Box::new(|| Ok(()));
        let job = status(service.start(body(), Some(standing)).unwrap()).await;
        assert!(job.get("status").text_eq("done"));
        assert!(!video.exists());
    }
}
