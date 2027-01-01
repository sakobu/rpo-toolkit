//! Stateless WebSocket handler — dispatches 3 nyx-bound operations + cancel.

use crate::error::ServerError;
use crate::handlers;
use crate::handlers::mc::McJobInput;
use crate::handlers::validate::ValidateJobInput;
use crate::job::{ActiveJob, JobEvent};
use crate::protocol::{ClientMessage, ProgressPhase, ServerMessage};
use anise::prelude::Almanac;
use axum::extract::ws::{Message, WebSocket};
use std::future::pending;
use std::sync::Arc;
use tokio::time::{interval, Duration};
use tracing::{debug, error, info};

/// WebSocket proxies typically time out at 60s; 30s keeps the connection alive
/// with margin. Heartbeats are only sent while a background job is active.
const HEARTBEAT_INTERVAL: Duration = Duration::from_secs(30);

/// Main per-connection WebSocket handler.
///
/// Runs the message loop until the client disconnects. Holds no persistent
/// state — each incoming message is self-contained.
///
/// At most one job computes at a time: a job is replaced only after it has
/// stopped. Every request gets exactly one final response, which is
/// `cancelled` for a job that was cancelled or replaced. Dropping the active
/// job when the loop ends stops it.
pub async fn handle_ws(mut ws: WebSocket, almanac: Arc<Almanac>) {
    info!("WebSocket connected");

    let mut active_job: Option<ActiveJob> = None;
    let mut heartbeat = interval(HEARTBEAT_INTERVAL);
    // tokio::time::interval fires the first tick immediately; this is harmless
    // because heartbeats are only sent when active_job.is_some() (which is false
    // on a fresh connection).
    let mut heartbeat_seq: u64 = 0;

    loop {
        tokio::select! {
            // ---- Incoming client message ----
            msg = ws.recv() => {
                let Some(msg) = msg else {
                    info!("WebSocket disconnected");
                    break;
                };
                let msg = match msg {
                    Ok(m) => m,
                    Err(e) => {
                        debug!("WebSocket recv error: {e}");
                        break;
                    }
                };
                match msg {
                    Message::Text(text) => {
                        handle_text_message(&text, &mut ws, &almanac, &mut active_job).await;
                    }
                    Message::Binary(_) => {
                        let err = ServerError::MalformedJson {
                            serde_message: "binary frames are not supported; send JSON text".to_owned(),
                        };
                        send_message(&mut ws, err.to_server_message(None)).await;
                    }
                    Message::Close(_) => break,
                    _ => {} // Ping/Pong handled by axum
                }
            }

            // ---- Progress or result of the background job ----
            event = next_job_event(&mut active_job) => match event {
                JobEvent::Progress(msg) => send_message(&mut ws, msg).await,
                JobEvent::Finished(msg) => {
                    active_job = None;
                    heartbeat_seq = 0;
                    heartbeat.reset();
                    send_message(&mut ws, msg).await;
                }
            },

            // ---- Heartbeat during long operations ----
            _ = heartbeat.tick() => {
                if active_job.is_some() {
                    heartbeat_seq += 1;
                    send_message(&mut ws, ServerMessage::Heartbeat { seq: heartbeat_seq }).await;
                }
            }
        }
    }
}

/// Next event of the active job. Waits forever when there is none.
async fn next_job_event(active_job: &mut Option<ActiveJob>) -> JobEvent {
    match active_job {
        Some(job) => job.next_event().await,
        None => pending().await,
    }
}

/// Dispatch a JSON text message: start a job, or cancel the running one.
async fn handle_text_message(
    text: &str,
    ws: &mut WebSocket,
    almanac: &Arc<Almanac>,
    active_job: &mut Option<ActiveJob>,
) {
    let msg: ClientMessage = match serde_json::from_str(text) {
        Ok(m) => m,
        Err(e) => {
            let err = ServerError::MalformedJson {
                serde_message: e.to_string(),
            };
            send_message(ws, err.to_server_message(None)).await;
            return;
        }
    };

    if let ClientMessage::Cancel { request_id } = msg {
        // A cancel that arrives after its job has ended must not hit the next one.
        let reply = match active_job.take_if(|job| job.request_id() == request_id) {
            Some(job) => job.stop().await,
            None => ServerMessage::Cancelled { request_id },
        };
        send_message(ws, reply).await;
        return;
    }

    if let Some(replaced) = active_job.take() {
        info!(request_id = replaced.request_id(), "Cancelling active job for new request");
        let reply = replaced.stop().await;
        send_message(ws, reply).await;
    }
    *active_job = start_job(msg, Arc::clone(almanac));
}

/// Start the background job for a request. `Cancel` starts none.
fn start_job(msg: ClientMessage, almanac: Arc<Almanac>) -> Option<ActiveJob> {
    match msg {
        // ---- ExtractDrag (~3s), without progress ----
        ClientMessage::ExtractDrag {
            request_id,
            chief_eci,
            deputy_eci,
            chief_config,
            deputy_config,
        } => Some(ActiveJob::spawn(request_id, move |handle| {
            let drag = handlers::handle_extract_drag(
                &chief_eci,
                &deputy_eci,
                &chief_config,
                &deputy_config,
                &almanac,
                handle.cancel_flag(),
            )?;
            Ok(ServerMessage::DragResult { request_id, drag })
        })),

        // ---- Validate (seconds) ----
        ClientMessage::Validate {
            request_id,
            mission,
            transfer,
            chief_eci,
            deputy_eci,
            chief_config,
            deputy_config,
            propagator,
            samples_per_leg,
            cola_burns,
            analytical_cola,
            cola_target_distance_km,
        } => {
            let input = ValidateJobInput {
                mission,
                propagator,
                transfer,
                chief_eci,
                deputy_eci,
                chief_config,
                deputy_config,
                samples_per_leg,
                cola_burns,
                analytical_cola,
                cola_target_distance_km,
            };
            Some(ActiveJob::spawn(request_id, move |handle| {
                let report = handle.controlled(ProgressPhase::Validate, |control| {
                    handlers::handle_validate(input, &almanac, control)
                })?;
                Ok(ServerMessage::ValidationResult { request_id, report: Box::new(report) })
            }))
        }

        // ---- Monte Carlo (minutes) ----
        ClientMessage::RunMc {
            request_id,
            mission,
            chief_eci,
            deputy_eci,
            chief_config,
            deputy_config,
            mission_config,
            propagator,
            drag_config,
            monte_carlo,
            covariance_report,
        } => Some(ActiveJob::spawn(request_id, move |handle| {
            let input = McJobInput {
                mission: &mission,
                chief_eci: &chief_eci,
                deputy_eci: &deputy_eci,
                chief_config: &chief_config,
                deputy_config: &deputy_config,
                mission_config: &mission_config,
                propagator_choice: propagator,
                drag_config,
                mc_config: &monte_carlo,
                covariance_report: covariance_report.as_ref(),
            };
            let report = handle.controlled(ProgressPhase::Mc, |control| {
                handlers::handle_mc(&input, &almanac, control)
            })?;
            Ok(ServerMessage::MonteCarloResult { request_id, report: Box::new(report) })
        })),

        ClientMessage::Cancel { .. } => None,
    }
}

/// Serialize and send a `ServerMessage` over the WebSocket.
async fn send_message(ws: &mut WebSocket, msg: ServerMessage) {
    match serde_json::to_string(&msg) {
        Ok(json) => {
            if let Err(e) = ws.send(Message::Text(json.into())).await {
                error!("Failed to send WebSocket message: {e}");
            }
        }
        Err(e) => {
            error!("Failed to serialize ServerMessage: {e}");
        }
    }
}
