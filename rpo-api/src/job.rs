//! Background jobs: one blocking computation with its own progress and
//! cancellation.
//!
//! A job owns everything it reports through. Dropping it cancels the
//! computation and takes its unread reports along, so nothing from an old job
//! can show up under a new one.

use std::future::pending;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use rpo_nyx::run_control::{RunControl, RunProgress};
use tokio::sync::watch;
use tokio::task::JoinHandle;
use tokio::time::{sleep_until, Duration, Instant};

use crate::error::ServerError;
use crate::protocol::{ProgressPhase, ServerMessage};

/// Shortest time between two progress messages. The engine reports thousands
/// of steps per second; ten updates per second look continuous.
const PROGRESS_INTERVAL: Duration = Duration::from_millis(100);

/// Latest report of a job, or `None` before the first one.
type LatestProgress = Option<(ProgressPhase, RunProgress)>;

/// The job's end of its connection to the WebSocket loop.
pub(crate) struct JobHandle {
    cancel: Arc<AtomicBool>,
    progress: watch::Sender<LatestProgress>,
}

impl JobHandle {
    /// Flag that is set when the job should stop.
    pub(crate) fn cancel_flag(&self) -> &AtomicBool {
        &self.cancel
    }

    /// Call `run` with a control that reports to the client and stops when the
    /// job is cancelled.
    pub(crate) fn controlled<T>(
        &self,
        phase: ProgressPhase,
        run: impl FnOnce(&RunControl<'_>) -> T,
    ) -> T {
        let on_progress = |progress| {
            // Keeps only the latest report, and never blocks.
            self.progress.send_replace(Some((phase, progress)));
        };
        run(&RunControl { cancel: &self.cancel, on_progress: &on_progress })
    }
}

/// A running background job.
pub(crate) struct ActiveJob {
    request_id: u64,
    cancel: Arc<AtomicBool>,
    progress: watch::Receiver<LatestProgress>,
    /// Earliest time for the next progress message.
    next_report: Instant,
    task: JoinHandle<Result<ServerMessage, ServerError>>,
}

/// What a running job has to tell the client.
pub(crate) enum JobEvent {
    /// The job is still running.
    Progress(ServerMessage),
    /// The job has ended. This is the response to its request.
    Finished(ServerMessage),
}

impl ActiveJob {
    /// Start `work` on a blocking thread. It returns the response to the
    /// request.
    pub(crate) fn spawn(
        request_id: u64,
        work: impl FnOnce(&JobHandle) -> Result<ServerMessage, ServerError> + Send + 'static,
    ) -> Self {
        let cancel = Arc::new(AtomicBool::new(false));
        let (progress_tx, progress) = watch::channel(None);
        let handle = JobHandle { cancel: Arc::clone(&cancel), progress: progress_tx };
        Self {
            request_id,
            cancel,
            progress,
            next_report: Instant::now(),
            task: tokio::task::spawn_blocking(move || work(&handle)),
        }
    }

    /// Request that started the job.
    pub(crate) fn request_id(&self) -> u64 {
        self.request_id
    }

    /// Wait for the next thing to tell the client. Must not be called again
    /// after [`JobEvent::Finished`].
    ///
    /// Safe to drop and call again, as `tokio::select!` does.
    pub(crate) async fn next_event(&mut self) -> JobEvent {
        let Self { request_id, progress, next_report, task, .. } = self;
        let request_id = *request_id;
        tokio::select! {
            biased;
            ended = task => JobEvent::Finished(
                ended
                    .unwrap_or_else(|source| Err(ServerError::JobCrashed { source }))
                    .unwrap_or_else(|e| e.to_server_message(Some(request_id))),
            ),
            (phase, report) = next_progress(progress, *next_report) => {
                *next_report = Instant::now() + PROGRESS_INTERVAL;
                JobEvent::Progress(ServerMessage::progress(request_id, phase, report))
            }
        }
    }

    /// Stop the computation, wait until it has stopped, and confirm it. A
    /// result that was about to arrive is discarded.
    pub(crate) async fn stop(mut self) -> ServerMessage {
        self.cancel.store(true, Ordering::Relaxed);
        // A crash while stopping also means that it has stopped.
        let _ = (&mut self.task).await;
        ServerMessage::Cancelled { request_id: self.request_id }
    }
}

impl Drop for ActiveJob {
    /// Stop the computation when its connection goes away.
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

/// Latest unread report, not before `earliest`. Waits forever once the job has
/// ended, because its result is what comes next.
async fn next_progress(
    progress: &mut watch::Receiver<LatestProgress>,
    earliest: Instant,
) -> (ProgressPhase, RunProgress) {
    sleep_until(earliest).await;
    while progress.changed().await.is_ok() {
        if let Some(report) = *progress.borrow_and_update() {
            return report;
        }
    }
    pending().await
}

#[cfg(test)]
mod tests {
    use super::*;
    use rpo_nyx::run_control::RunStage;

    fn report(completed: u32) -> RunProgress {
        RunProgress {
            stage: RunStage::Samples { completed, total: 4 },
            fraction: f64::from(completed) / 4.0,
        }
    }

    /// Report once, then work until cancelled.
    fn endless(handle: &JobHandle) -> Result<ServerMessage, ServerError> {
        handle.controlled(ProgressPhase::Mc, |control| {
            (control.on_progress)(report(1));
            while !control.cancel.load(Ordering::Relaxed) {
                std::thread::sleep(std::time::Duration::from_millis(1));
            }
        });
        Err(ServerError::Cancelled)
    }

    #[tokio::test]
    async fn progress_carries_the_id_of_its_own_job() {
        let mut first = ActiveJob::spawn(1, endless);
        let mut second = ActiveJob::spawn(2, endless);
        for (job, id) in [(&mut second, 2), (&mut first, 1)] {
            match job.next_event().await {
                JobEvent::Progress(ServerMessage::Progress { request_id, fraction, .. }) => {
                    assert_eq!(request_id, id);
                    assert!((fraction - 0.25).abs() < f64::EPSILON);
                }
                JobEvent::Progress(other) | JobEvent::Finished(other) => {
                    panic!("expected progress, got {other:?}")
                }
            }
        }
    }

    /// The confirmation comes after the work has ended, not before.
    #[tokio::test]
    async fn stop_waits_for_the_work_to_end() {
        let ended = Arc::new(AtomicBool::new(false));
        let ended_in_job = Arc::clone(&ended);
        let job = ActiveJob::spawn(7, move |handle| {
            let result = endless(handle);
            std::thread::sleep(std::time::Duration::from_millis(50));
            ended_in_job.store(true, Ordering::Relaxed);
            result
        });
        let reply = job.stop().await;
        assert!(ended.load(Ordering::Relaxed));
        assert!(matches!(reply, ServerMessage::Cancelled { request_id: 7 }));
    }

    /// Without this, a client would wait forever for a job that panicked.
    #[tokio::test]
    async fn a_crashed_job_answers_with_an_error() {
        let mut job = ActiveJob::spawn(3, |_| panic!("test crash"));
        assert!(matches!(
            job.next_event().await,
            JobEvent::Finished(ServerMessage::Error { request_id: Some(3), .. })
        ));
    }
}
