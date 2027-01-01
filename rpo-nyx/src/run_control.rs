//! Progress reports and cancellation for computations that fly many
//! full-physics trajectories.
//!
//! The caller passes a [`RunControl`]. Inside the engine a `FlightMeter` counts
//! the flight time simulated so far, so progress moves with every propagation
//! step and a cancelled run stops at the next one.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, PoisonError};

use crate::nyx_bridge::NyxBridgeError;

/// Hooks for a caller that follows a run, such as the API server.
pub struct RunControl<'a> {
    /// Set to `true` to stop the run. It is checked after every propagation
    /// step, and the run then returns [`NyxBridgeError::Cancelled`].
    pub cancel: &'a AtomicBool,
    /// Called after every propagation step, from any worker thread and one call
    /// at a time. Workers wait for it, so it must return quickly.
    pub on_progress: &'a (dyn Fn(RunProgress) + Sync),
}

/// How far a run has come.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunProgress {
    /// What is being flown.
    pub stage: RunStage,
    /// Simulated flight time as a fraction of the planned total, in `[0, 1]`.
    /// It never decreases. It ends below 1 when a part is not flown, such as a
    /// transfer that is too low or the rest of a sample that failed.
    pub fraction: f64,
}

/// Part of a run that is being flown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RunStage {
    /// Validation leg without its avoidance burns, for comparison.
    BaselineLeg {
        /// Position of the leg in the mission, counted from 1.
        number: usize,
        /// Number of legs in the mission.
        total: usize,
    },
    /// Validation leg as planned.
    Leg {
        /// Position of the leg in the mission, counted from 1.
        number: usize,
        /// Number of legs in the mission.
        total: usize,
    },
    /// Far-field transfer to the mission start.
    Transfer,
    /// Monte Carlo samples, flown in parallel.
    Samples {
        /// Samples that have ended, failed ones included.
        completed: u32,
        /// Number of samples in the ensemble.
        total: u32,
    },
}

/// Flight time and stage, updated together so that reports stay in order.
struct MeterState {
    flown_s: f64,
    stage: RunStage,
}

/// Counts simulated flight time against a planned total, reports it to the
/// [`RunControl`] and stops the run when that is cancelled.
///
/// Shared by all threads of a run. Flight time is per spacecraft: one second
/// flown by chief and deputy counts as two.
pub(crate) struct FlightMeter<'a> {
    control: Option<&'a RunControl<'a>>,
    planned_s: f64,
    state: Mutex<MeterState>,
}

impl<'a> FlightMeter<'a> {
    /// Meter for a run that flies `planned_s` seconds, starting with `stage`.
    /// Without a `control` it never cancels and reports to nobody.
    ///
    /// # Invariants
    /// - `planned_s > 0`
    pub(crate) const fn new(
        control: Option<&'a RunControl<'a>>,
        planned_s: f64,
        stage: RunStage,
    ) -> Self {
        Self {
            control,
            planned_s,
            state: Mutex::new(MeterState { flown_s: 0.0, stage }),
        }
    }

    /// Fail if the run was cancelled.
    ///
    /// # Errors
    /// Returns [`NyxBridgeError::Cancelled`] once the cancel flag is set.
    pub(crate) fn check(&self) -> Result<(), NyxBridgeError> {
        match self.control {
            Some(control) => check_cancel(control.cancel),
            None => Ok(()),
        }
    }

    /// Count a propagation step of `step_s` seconds by one spacecraft.
    ///
    /// # Errors
    /// Returns [`NyxBridgeError::Cancelled`] once the cancel flag is set.
    pub(crate) fn advance(&self, step_s: f64) -> Result<(), NyxBridgeError> {
        self.check()?;
        self.update(|state| state.flown_s += step_s);
        Ok(())
    }

    /// Continue with another stage.
    pub(crate) fn enter(&self, stage: RunStage) {
        self.update(|state| state.stage = stage);
    }

    /// Count a Monte Carlo sample as ended.
    pub(crate) fn complete_sample(&self) {
        self.update(|state| {
            if let RunStage::Samples { completed, .. } = &mut state.stage {
                *completed += 1;
            }
        });
    }

    /// Change the state and report it. Reporting under the lock keeps reports
    /// from several threads in order.
    fn update(&self, change: impl FnOnce(&mut MeterState)) {
        let Some(control) = self.control else {
            return;
        };
        let mut state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        change(&mut state);
        (control.on_progress)(RunProgress {
            stage: state.stage,
            fraction: (state.flown_s / self.planned_s).min(1.0),
        });
    }
}

/// Fail if `cancel` is set.
///
/// # Errors
/// Returns [`NyxBridgeError::Cancelled`] once the flag is set.
pub(crate) fn check_cancel(cancel: &AtomicBool) -> Result<(), NyxBridgeError> {
    if cancel.load(Ordering::Relaxed) {
        Err(NyxBridgeError::Cancelled)
    } else {
        Ok(())
    }
}

/// Meter for tests that fly single legs and follow nothing.
#[cfg(test)]
pub(crate) static UNTRACKED: FlightMeter<'static> = FlightMeter::new(None, 1.0, RunStage::Transfer);

/// Run `work` while every thread of rayon's global pool is occupied, as it is
/// during another ensemble. Returns `None` if `work` waited for that pool.
#[cfg(test)]
pub(crate) fn with_busy_global_pool<T>(work: impl FnOnce() -> T) -> Option<T> {
    use std::sync::Barrier;
    use std::time::{Duration, Instant};

    /// Far longer than a cancelled run needs, which is one propagation step.
    const HOLD: Duration = Duration::from_secs(10);

    /// Two tests that each hold half of the pool would wait forever.
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());
    let _guard = ONE_AT_A_TIME.lock().unwrap_or_else(PoisonError::into_inner);

    let occupied = Barrier::new(rayon::current_num_threads() + 1);
    let done = AtomicBool::new(false);
    std::thread::scope(|scope| {
        scope.spawn(|| {
            rayon::broadcast(|_| {
                occupied.wait();
                let start = Instant::now();
                while !done.load(Ordering::Relaxed) && start.elapsed() < HOLD {
                    std::thread::sleep(Duration::from_millis(1));
                }
            });
        });
        occupied.wait();
        let start = Instant::now();
        let result = work();
        done.store(true, Ordering::Relaxed);
        (start.elapsed() < HOLD).then_some(result)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const START: RunStage = RunStage::Samples { completed: 0, total: 4 };

    /// Steps from several threads add up and are reported in order.
    #[test]
    fn reports_from_threads_never_decrease() {
        let seen = Mutex::new(Vec::new());
        let cancel = AtomicBool::new(false);
        let on_progress = |p: RunProgress| seen.lock().unwrap().push(p);
        let control = RunControl { cancel: &cancel, on_progress: &on_progress };
        // 4 threads x 64 steps of 1 s: exact in binary, so no tolerance.
        let meter = FlightMeter::new(Some(&control), 256.0, START);

        std::thread::scope(|scope| {
            for _ in 0..4 {
                scope.spawn(|| {
                    (0..64).for_each(|_| meter.advance(1.0).unwrap());
                    meter.complete_sample();
                });
            }
        });

        let seen = seen.into_inner().unwrap();
        assert_eq!(seen.len(), 4 * 65);
        assert!(seen.windows(2).all(|w| w[1].fraction >= w[0].fraction));
        let last = seen.last().unwrap();
        assert!((last.fraction - 1.0).abs() < f64::EPSILON);
        assert_eq!(last.stage, RunStage::Samples { completed: 4, total: 4 });
    }

    /// A cancelled run stops at its next step and reports nothing more.
    #[test]
    fn cancel_stops_the_next_step() {
        let reports = Mutex::new(0);
        let cancel = AtomicBool::new(false);
        let on_progress = |_: RunProgress| *reports.lock().unwrap() += 1;
        let control = RunControl { cancel: &cancel, on_progress: &on_progress };
        let meter = FlightMeter::new(Some(&control), 10.0, START);

        meter.advance(1.0).unwrap();
        cancel.store(true, Ordering::Relaxed);
        assert!(matches!(meter.advance(1.0), Err(NyxBridgeError::Cancelled)));
        assert!(matches!(meter.check(), Err(NyxBridgeError::Cancelled)));
        assert_eq!(*reports.lock().unwrap(), 1);
    }
}
