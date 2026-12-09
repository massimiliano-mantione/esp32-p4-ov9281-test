//! Edge detection on core 0 (the camera core has no time for it: ~7 ms per frame next to 5 ms
//! of encoding in a 7.3 ms frame).
//!
//! The camera core describes each frame it encodes in a `Job`: one per encoder output buffer,
//! so a job stays valid until the camera core starts the frame after next in the same buffer.
//! At the frame's start it writes the rectangles, their output buffers and the kernel parameters,
//! then, as each rectangle completes, appends it to the job's order (the order the host tool
//! processes them in: it matters once the edgel budget runs out), and at the frame's end the
//! frame's metadata. Core 0's `edge_task` follows the oldest job it has not finished, runs the
//! detector on each rectangle as it becomes ready, and publishes the frame's `FrameResult`
//! (triple buffer, `results::Publisher`) when the last one is done.
//!
//! No locks: each job has a generation (0 while the camera core rewrites its description). If a
//! job's generation changes under core 0 (the camera core reused the buffer: core 0 fell more
//! than a frame behind, or the frame was dropped and its buffer restarted), the frame is
//! abandoned, like a torn slice: whatever was read may be from the new frame.
//!
//! The PIE is enabled on core 0 for the detector's kernels; only this task uses it there (esp-rtos
//! does not save the q registers).

use core::cell::UnsafeCell;
use core::future::poll_fn;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering::SeqCst};
use core::task::Poll;

use embassy_sync::waitqueue::AtomicWaker;

use crate::rects::Rect;
use crate::results::{self, FrameEdges, RESULT_RECTS};
use crate::slots;

/// Rectangles per job (edge detection runs on the first `JOB_RECTS` only).
pub const JOB_RECTS: usize = RESULT_RECTS;

/// What the camera core knows about a frame once it is complete.
#[derive(Clone, Copy, Debug, Default)]
pub struct FrameMeta {
    pub frame: u32,
    pub t_last_slice_us: u32,
    pub encode_us: u32,
    pub copy_us: u32,
    pub gray_lo: u16,
    pub gray_hi: u16,
    /// The slot this frame was saved to with its processed output: core 0 adds the segments.
    pub slot: Option<usize>,
}

struct JobData {
    n_rects: usize,
    rects: [Rect; JOB_RECTS],
    /// Output of each rectangle (pointer, pixels).
    outs: [(usize, usize); JOB_RECTS],
    params: [i16; 16],
    /// Rectangles in the order they completed (`ready` of them).
    order: [u8; JOB_RECTS],
    meta: FrameMeta,
}

struct Job {
    /// Generation (from 1; 0 while the description is being written).
    gen: AtomicU32,
    /// Entries of `order` written.
    ready: AtomicU32,
    /// `meta` written: no more rectangles.
    finished: AtomicBool,
    data: UnsafeCell<JobData>,
}

// The protocol in the module documentation makes the shared `data` safe.
unsafe impl Sync for Job {}

impl Job {
    const fn new() -> Self {
        Self {
            gen: AtomicU32::new(0),
            ready: AtomicU32::new(0),
            finished: AtomicBool::new(false),
            data: UnsafeCell::new(JobData {
                n_rects: 0,
                rects: [Rect::new(0, 0, 0, 0, 1); JOB_RECTS],
                outs: [(0, 0); JOB_RECTS],
                params: [0; 16],
                order: [0; JOB_RECTS],
                meta: FrameMeta { frame: 0, t_last_slice_us: 0, encode_us: 0, copy_us: 0, gray_lo: 0, gray_hi: 0, slot: None },
            }),
        }
    }
}

static JOBS: [Job; 2] = [Job::new(), Job::new()];
/// Bumped by the camera core at each change to a job; `edge_task` waits for it to move.
static CHANGES: AtomicU32 = AtomicU32::new(0);
static WAKER: AtomicWaker = AtomicWaker::new();
/// The detector, built (and benchmarked) on the camera core at set-up, taken by `edge_task`.
static DETECTOR: core::sync::atomic::AtomicPtr<FrameEdges> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());

/// Statistics for the report (core 0): frames published, abandoned, time spent on the published
/// ones and in all (us).
pub static PUBLISHED: AtomicU32 = AtomicU32::new(0);
pub static ABANDONED: AtomicU32 = AtomicU32::new(0);
pub static EDGE_US: AtomicU32 = AtomicU32::new(0);
pub static BUSY_US: AtomicU32 = AtomicU32::new(0);

/// Hand the detector to core 0 (once, before `edge_task` starts).
pub fn set_detector(fe: alloc::boxed::Box<FrameEdges>) {
    DETECTOR.store(alloc::boxed::Box::into_raw(fe), SeqCst);
}

/// The camera core's end.
pub struct JobWriter {
    k: usize,
    gen: u32,
    n: u32,
    active: bool,
}

impl JobWriter {
    pub const fn new() -> Self {
        Self { k: 0, gen: 0, n: 0, active: false }
    }

    /// A frame starts in output buffer `k`, with these rectangles (`output(i)`: rectangle `i`'s
    /// output buffer) and kernel parameters.
    pub fn start(&mut self, k: usize, rects: &[Rect], output: impl Fn(usize) -> (*const u16, usize), params: [i16; 16]) {
        let job = &JOBS[k];
        job.gen.store(0, SeqCst);
        job.ready.store(0, SeqCst);
        job.finished.store(false, SeqCst);
        let d = unsafe { &mut *job.data.get() };
        d.n_rects = rects.len().min(JOB_RECTS);
        d.rects[..d.n_rects].copy_from_slice(&rects[..d.n_rects]);
        for i in 0..d.n_rects {
            let (p, n) = output(i);
            d.outs[i] = (p as usize, n);
        }
        d.params = params;
        self.gen = self.gen.wrapping_add(1).max(1);
        job.gen.store(self.gen, SeqCst);
        (self.k, self.n, self.active) = (k, 0, true);
        changed();
    }

    /// Rectangle `i` of the frame is complete (call `notify` after a batch).
    pub fn rect_done(&mut self, i: usize) {
        if !self.active || i >= JOB_RECTS {
            return;
        }
        let job = &JOBS[self.k];
        unsafe { (*job.data.get()).order[self.n as usize] = i as u8 };
        self.n += 1;
        job.ready.store(self.n, SeqCst);
    }

    /// Wake core 0 for the rectangles completed since the last call.
    pub fn notify(&self) {
        changed();
    }

    /// The frame is complete (after the slot header, if any, is written).
    pub fn finish(&mut self, meta: FrameMeta) {
        if !self.active {
            return;
        }
        let job = &JOBS[self.k];
        unsafe { (*job.data.get()).meta = meta };
        job.finished.store(true, SeqCst);
        self.active = false;
        changed();
    }
}

fn changed() {
    CHANGES.fetch_add(1, SeqCst);
    WAKER.wake();
}

/// Wait for the camera core to change something after `seen` (a `CHANGES` value).
async fn wait_change(seen: u32) {
    poll_fn(|cx| {
        WAKER.register(cx.waker());
        if CHANGES.load(SeqCst) != seen { Poll::Ready(()) } else { Poll::Pending }
    })
    .await
}

/// Core 0: edge detection of the frames the camera core encodes, results to `results::Receiver`.
#[embassy_executor::task]
pub async fn edge_task() {
    let fe = DETECTOR.swap(core::ptr::null_mut(), SeqCst);
    assert!(!fe.is_null(), "edge task: no detector");
    let fe = unsafe { &mut *fe };
    let mut publisher = results::Publisher::new();
    // Every generation up to this one is published or abandoned.
    let mut done_gen = 0u32;
    loop {
        let seen = CHANGES.load(SeqCst);
        // The oldest job not done yet.
        let pick = (0..2)
            .filter_map(|k| {
                let g = JOBS[k].gen.load(SeqCst);
                (g != 0 && g.wrapping_sub(done_gen) as i32 > 0).then_some((g, k))
            })
            .min_by_key(|&(g, _)| g.wrapping_sub(done_gen));
        let Some((gen, k)) = pick else {
            wait_change(seen).await;
            continue;
        };
        let job = &JOBS[k];
        let d = unsafe { &*job.data.get() };
        let n_rects = d.n_rects;
        fe.start(&d.params);
        publisher.back().clear(n_rects);
        let (mut next, mut edge_us) = (0u32, 0u32);
        let valid = loop {
            let seen = CHANGES.load(SeqCst);
            if job.gen.load(SeqCst) != gen {
                break false;
            }
            let finished = job.finished.load(SeqCst);
            let ready = job.ready.load(SeqCst);
            if next < ready {
                let i = d.order[next as usize] as usize;
                next += 1;
                let (p, n) = d.outs[i];
                let out = unsafe { core::slice::from_raw_parts(p as *const u16, n) };
                let t = crate::now_us();
                fe.rect(i, &d.rects[i], out, publisher.back());
                let dt = crate::now_us().wrapping_sub(t);
                edge_us += dt;
                BUSY_US.fetch_add(dt, SeqCst);
                continue;
            }
            if finished {
                break job.gen.load(SeqCst) == gen;
            }
            wait_change(seen).await;
        };
        done_gen = gen;
        if !valid {
            ABANDONED.fetch_add(1, SeqCst);
            continue;
        }
        let m = d.meta;
        if job.gen.load(SeqCst) != gen {
            ABANDONED.fetch_add(1, SeqCst);
            continue;
        }
        let r = publisher.back();
        (r.frame, r.t_last_slice_us) = (m.frame, m.t_last_slice_us);
        (r.encode_us, r.edge_us, r.copy_us) = (m.encode_us, edge_us, m.copy_us);
        (r.gray_lo, r.gray_hi) = (m.gray_lo, m.gray_hi);
        r.t_ready_us = crate::now_us();
        publisher.publish();
        if let Some(slot) = m.slot {
            // The frame's segments, for the host to check (CPU writes: ~3 KB at most, only while
            // capturing). The camera core wrote the header (edges_bytes 0) before `finish`.
            let edges = publisher.last().edges();
            let bytes = core::mem::size_of_val(edges).min(slots::EDGES_BYTES);
            unsafe {
                core::ptr::copy_nonoverlapping(edges.as_ptr().cast::<u8>(), slots::ptr(slot).add(slots::edges_offset()), bytes);
                let field = slots::ptr(slot).add(core::mem::offset_of!(slots::SlotHeader, edges_bytes)).cast::<u32>();
                field.write_unaligned(bytes as u32);
            }
            slots::write_back(slot, slots::edges_offset(), bytes);
            slots::write_back(slot, core::mem::offset_of!(slots::SlotHeader, edges_bytes), 4);
        }
        PUBLISHED.fetch_add(1, SeqCst);
        EDGE_US.fetch_add(edge_us, SeqCst);
        // On core 0 the robot executor (priority 2) does not preempt this one (priority 1): let it
        // take the result now, not when this task next waits (measured: 3.7 ms -> 11 us).
        embassy_futures::yield_now().await;
    }
}
