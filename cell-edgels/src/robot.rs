//! The robot logic (core 0): one synchronous step per frame, called by the edge task
//! (`edge_task.rs`) as soon as the frame's last rectangle is detected. The robot can only decide
//! on a whole frame, so the step runs in the same loop as edge detection: no hand-off, no
//! preemption of the detector, and the newest result is used where it was built.
//!
//! The step must stay short (it delays the detector on the next frame's rectangles) and must not
//! wait.

use core::sync::atomic::{AtomicPtr, AtomicU32, AtomicU8, Ordering::SeqCst};

use crate::results::FrameResult;
use crate::slots::Command;
use crate::{COMMANDS, HEAD_SWEEP, LF_BIN, LF_WIDTH, PREVIEW_IDLE, PREVIEW_READY, PREVIEW_WANTED, ROBOT, Robot, WIDTH};

/// Statistics for the report (core 0).
pub static STEPS: AtomicU32 = AtomicU32::new(0);
/// Last slice in memory -> step start (us).
pub static LAT_SUM: AtomicU32 = AtomicU32::new(0);
pub static LAT_MAX: AtomicU32 = AtomicU32::new(0);
/// Duration of a step (us).
pub static STEP_MAX: AtomicU32 = AtomicU32::new(0);
/// Edgels and segments of the frames stepped on.
pub static EDGELS_SUM: AtomicU32 = AtomicU32::new(0);
pub static SEGMENTS_SUM: AtomicU32 = AtomicU32::new(0);
pub static SEGMENTS_MAX: AtomicU32 = AtomicU32::new(0);
pub static SEGMENTS_DROPPED: AtomicU32 = AtomicU32::new(0);
/// Frames with rectangles cut by the edgel budget.
pub static TRUNCATED: AtomicU32 = AtomicU32::new(0);
/// Frames from the result that asked for a move to the first frame with it.
pub static MOVE_LAG_MIN: AtomicU32 = AtomicU32::new(u32::MAX);
pub static MOVE_LAG_MAX: AtomicU32 = AtomicU32::new(0);
/// A copy of one result for the report to print (`EDGE_PRINT_*`): the report sets WANTED, the
/// step fills `EDGE_SNAPSHOT` (allocated by the report) and sets READY.
pub static EDGE_PRINT: AtomicU8 = AtomicU8::new(PREVIEW_IDLE);
pub static EDGE_SNAPSHOT: AtomicPtr<FrameResult> = AtomicPtr::new(core::ptr::null_mut());

pub struct Logic {
    /// Line follower head sweep: the position asked for, and the frame whose result asked.
    pending: Option<(u16, u32)>,
    sweep_k: u32,
}

impl Logic {
    pub const fn new() -> Self {
        Self { pending: None, sweep_k: 0 }
    }

    /// One frame's result (complete: every rectangle detected).
    pub fn step(&mut self, r: &FrameResult) {
        let t = crate::now_us();
        STEPS.fetch_add(1, SeqCst);
        let latency = t.wrapping_sub(r.t_last_slice_us);
        LAT_SUM.fetch_add(latency, SeqCst);
        LAT_MAX.fetch_max(latency, SeqCst);
        EDGELS_SUM.fetch_add(r.edgels, SeqCst);
        SEGMENTS_SUM.fetch_add(r.n_edges as u32, SeqCst);
        SEGMENTS_MAX.fetch_max(r.n_edges as u32, SeqCst);
        SEGMENTS_DROPPED.fetch_add(r.edges_dropped as u32, SeqCst);
        if r.rects().iter().any(|x| x.truncated) {
            TRUNCATED.fetch_add(1, SeqCst);
        }
        if EDGE_PRINT.load(SeqCst) == PREVIEW_WANTED {
            let p = EDGE_SNAPSHOT.load(SeqCst);
            if !p.is_null() {
                // WANTED: the step owns the snapshot until it publishes READY.
                unsafe { *p = *r };
                EDGE_PRINT.store(PREVIEW_READY, SeqCst);
            }
        }
        if ROBOT == Robot::LineFollower && HEAD_SWEEP {
            self.head_sweep(r);
        }
        STEP_MAX.fetch_max(crate::now_us().wrapping_sub(t), SeqCst);
    }

    /// Test of `MoveX`: the line follower's rectangles back and forth across the window, 8 px
    /// at bin 1, each move asked once the previous one is seen applied.
    fn head_sweep(&mut self, r: &FrameResult) {
        if r.n_rects == 0 {
            return;
        }
        let x_now = r.rects[0].x;
        match self.pending {
            Some((x, asked_at)) if x == x_now => {
                let lag = r.frame.wrapping_sub(asked_at);
                MOVE_LAG_MIN.fetch_min(lag, SeqCst);
                MOVE_LAG_MAX.fetch_max(lag, SeqCst);
                self.pending = None;
            }
            Some(_) => return, // not applied yet
            None => {}
        }
        let w = LF_WIDTH as u32;
        let step = 8 * LF_BIN as u32;
        let (lo, hi) = (8 * LF_BIN as u32, WIDTH - 8 * LF_BIN as u32 - w);
        let n = (hi - lo) / step;
        self.sweep_k = (self.sweep_k + 1) % (2 * n);
        let x = (lo + step * if self.sweep_k < n { self.sweep_k } else { 2 * n - self.sweep_k }) as u16;
        if COMMANDS.try_send(Command::MoveX { first: 0, last: r.n_rects - 1, x }).is_ok() {
            self.pending = Some((x, r.frame));
        }
    }
}
