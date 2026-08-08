//! Pacing a [`LoadCell`] that has no hardware to wait for.
//!
//! # The bug this exists to prevent
//!
//! The measurement loop carries no timer. It relies on
//! [`LoadCell::read_raw`] blocking until the converter signals a fresh
//! conversion, which is what paces acquisition at the ADC rate — see the trait's
//! own documentation. Every real driver satisfies that: the HX711 polls its data
//! pin, the NAU7802 and ADS1220 wait on DRDY.
//!
//! [`MockLoadCell`](super::mock::MockLoadCell) does not. It computes its sample
//! arithmetically and can return one immediately, and a `read_raw` with no
//! `await` that yields turns the measurement loop into a tight spin. On a
//! cooperative executor that is fatal and *silent*: no other task ever runs
//! again, the BLE link dies of supervision timeout with no panic and no
//! disconnect event to log, and the generated waveform races ahead at CPU speed
//! while the counter-derived timestamps still look perfectly spaced. It was
//! caught on hardware, not in CI, because nothing in a host test runs an
//! executor.
//!
//! [`Paced`] restores the contract by wrapping a load cell with a [`Pacer`] that
//! must yield before each sample. The trait is here, clock-free, so the property
//! can be host-tested; the firmware supplies the one implementation that knows
//! about time.

use super::LoadCell;

/// Something that yields once per acquisition period.
///
/// Implementors must actually *suspend* — returning `Poll::Ready` on the first
/// poll would reintroduce exactly the spin [`Paced`] exists to prevent, which is
/// what [`Paced::read_raw`]'s test asserts against.
#[allow(async_fn_in_trait)]
pub trait Pacer {
    /// Wait until the next sample is due.
    async fn wait_next(&mut self);

    /// Resynchronise the schedule to now, at the start of a measurement run.
    ///
    /// Required rather than defaulted: a pacer owns a clock, the loop stops
    /// polling it between runs, and what to do about the gap is exactly the
    /// decision an implementor must not make by accident. See [`Schedule`].
    fn reset(&mut self);
}

/// The deadline arithmetic behind a [`Pacer`], kept clock-free so it can be
/// host-tested.
///
/// A pacer needs a clock and a timer, which is why the implementation lives in
/// the firmware. What went wrong, though, was not the waiting — it was the
/// bookkeeping around it, and that is pure arithmetic. So the arithmetic lives
/// here with its tests, and the firmware supplies only "sleep until this
/// instant".
///
/// # The bug this exists to prevent
///
/// This was written with embassy's `Ticker`, whose `next()` advances its
/// deadline by exactly one period per tick and never skips a missed one. The
/// measurement loop polls the pacer **only while a run is active**, so every
/// second spent stopped left `rate_hz` ticks already due. The next run then read
/// them back to back, as fast as the CPU could synthesise samples.
///
/// Measured on hardware at 320 Hz: a 30 s pause made the following run dump
/// ~9600 samples in under a second, overrun the 8-packet queue, log 2928
/// dropped packets blamed on BLE, and open its timeline ~30 s from zero — the
/// first delivered timestamp was 6 439 062 µs where the API contract says 1562 µs.
/// Everything downstream still looked perfect, because counter-derived
/// timestamps stay evenly spaced no matter how fast the samples behind them
/// arrive.
///
/// (The capture came from the controller this firmware was ported *from*. The
/// controller is not the point and naming it here would date the note; the
/// arithmetic below is the same on any of them, which is why it is tested here
/// rather than on a board.)
///
/// Real drivers cannot do this: they wait on DRDY and the converter has no
/// backlog to hand back. It is a mock-only failure — and a mock that
/// time-compresses the start of every run is lying about the one thing it exists
/// to exercise.
///
/// [`next_deadline`](Schedule::next_deadline) therefore **drops** missed ticks
/// instead of replaying them. Falling behind costs the samples that were never
/// taken, which is the truth; it does not manufacture them later at the wrong
/// speed.
pub struct Schedule {
    period_us: u64,
    next_us: u64,
}

impl Schedule {
    /// A schedule ticking at `rate_hz`, with its first sample one period from
    /// `now_us`.
    pub fn new(rate_hz: u32, now_us: u64) -> Self {
        let period_us = period_us(rate_hz);
        Self {
            period_us,
            next_us: now_us.saturating_add(period_us),
        }
    }

    /// The interval between samples, in microseconds.
    pub const fn period_us(&self) -> u64 {
        self.period_us
    }

    /// Restart the schedule from `now_us`, discarding any accumulated lateness.
    pub fn reset(&mut self, now_us: u64) {
        self.next_us = now_us.saturating_add(self.period_us);
    }

    /// The instant to sleep until for the next sample.
    ///
    /// Always **strictly** in the future, which is what keeps the caller's wait
    /// a real suspension point rather than an immediate return — the property
    /// [`Paced`] exists to guarantee. On schedule the deadline advances by
    /// exactly one period, so the rate does not drift by however long producing
    /// each sample took; behind schedule it resynchronises to `now_us` and the
    /// missed ticks are gone.
    pub fn next_deadline(&mut self, now_us: u64) -> u64 {
        if self.next_us <= now_us {
            self.next_us = now_us.saturating_add(self.period_us);
        }
        let deadline = self.next_us;
        self.next_us = deadline.saturating_add(self.period_us);
        deadline
    }
}

/// Sample period for `rate_hz`, rounded to the nearest microsecond.
///
/// Every rate the mock offers (80, 250, 320, 1000 Hz) divides 1 000 000 exactly,
/// so the rounding is currently inert; it is here so an odd rate degrades into a
/// microsecond of wall-clock error rather than a panic. Reported timestamps are
/// counter-derived and unaffected either way.
fn period_us(rate_hz: u32) -> u64 {
    let rate = rate_hz.max(1) as u64;
    (1_000_000 + rate / 2) / rate
}

/// A [`LoadCell`] paced by a [`Pacer`] instead of by hardware.
///
/// Every method delegates; only [`read_raw`](Paced::read_raw) adds behaviour,
/// waiting for the pacer before producing a sample.
pub struct Paced<L, P> {
    inner: L,
    pacer: P,
}

impl<L, P> Paced<L, P> {
    /// Wrap `inner`, pacing its samples with `pacer`.
    pub const fn new(inner: L, pacer: P) -> Self {
        Self { inner, pacer }
    }

    /// The wrapped load cell, for driver-specific configuration.
    pub const fn inner(&self) -> &L {
        &self.inner
    }

    /// The wrapped load cell, mutably.
    pub const fn inner_mut(&mut self) -> &mut L {
        &mut self.inner
    }
}

impl<L: LoadCell, P: Pacer> LoadCell for Paced<L, P> {
    type Error = L::Error;

    /// Wait for the pacer, then take a sample.
    ///
    /// The pacer is awaited **before** the read and unconditionally, so the loop
    /// runs at the paced rate even when the inner cell is instantaneous.
    async fn read_raw(&mut self) -> Result<i32, Self::Error> {
        self.pacer.wait_next().await;
        self.inner.read_raw().await
    }

    /// Resynchronise the pacer, then let the inner cell prepare itself.
    ///
    /// The pacer stopped being polled when the last run ended, so by now its
    /// schedule is however stale the gap between runs was long. Resetting it
    /// here is what stops that gap from being repaid as a burst of samples over
    /// the first moments of the new run.
    fn start_run(&mut self) {
        self.pacer.reset();
        self.inner.start_run();
    }

    fn to_kg(&self, raw: i32) -> f32 {
        self.inner.to_kg(raw)
    }

    /// Not paced: taring averages a burst of samples in one go and is not part
    /// of the streaming loop, so slowing it to the ADC rate would only make the
    /// command take longer to answer.
    async fn tare(&mut self) -> Result<(), Self::Error> {
        self.inner.tare().await
    }

    /// Not paced, for the same reason as [`tare`](Paced::tare).
    async fn perform_calibration(&mut self) -> Result<f32, Self::Error> {
        self.inner.perform_calibration().await
    }

    fn apply_multi_point_calibration(&mut self, points: &[(f32, f32)]) -> bool {
        self.inner.apply_multi_point_calibration(points)
    }

    fn current_calibration_factor(&self) -> f32 {
        self.inner.current_calibration_factor()
    }

    fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
        self.inner.get_calibration_factor()
    }

    fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
        self.inner.default_calibration_factor()
    }

    async fn power_up(&mut self) -> Result<(), Self::Error> {
        self.inner.power_up().await
    }

    async fn power_down(&mut self) -> Result<(), Self::Error> {
        self.inner.power_down().await
    }
}

/// Pacing changes when samples are produced, not what they are made of, so a
/// paced cell is reconfigured exactly like the cell inside it.
///
/// Without this the wrapper would satisfy [`LoadCell`] but not
/// [`Sensor`](super::Sensor), and a test-mode build would need a bespoke
/// newtype on the board just to forward two methods — which is what it used to
/// have.
impl<L: super::Configurable, P> super::Configurable for Paced<L, P> {
    fn config(&self) -> &super::waveform::WaveformConfig {
        self.inner.config()
    }

    fn set_config(&mut self, config: super::waveform::WaveformConfig) {
        self.inner.set_config(config)
    }
}

#[cfg(test)]
mod tests {
    use core::{
        future::Future,
        pin::pin,
        task::{Context, Poll, RawWaker, RawWakerVTable, Waker},
    };

    use super::*;

    /// A load cell that answers instantly — the shape that caused the hang.
    #[derive(Default)]
    struct InstantCell {
        reads: u32,
        starts: u32,
    }

    impl LoadCell for InstantCell {
        type Error = ();

        async fn read_raw(&mut self) -> Result<i32, Self::Error> {
            self.reads += 1;
            Ok(self.reads as i32)
        }

        fn start_run(&mut self) {
            self.starts += 1;
        }

        fn to_kg(&self, raw: i32) -> f32 {
            raw as f32
        }

        async fn tare(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }

        async fn perform_calibration(&mut self) -> Result<f32, Self::Error> {
            Ok(0.0)
        }

        fn apply_multi_point_calibration(&mut self, _points: &[(f32, f32)]) -> bool {
            true
        }

        fn current_calibration_factor(&self) -> f32 {
            1.0
        }

        fn get_calibration_factor(&mut self) -> Result<f32, Self::Error> {
            Ok(1.0)
        }

        fn default_calibration_factor(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }

        async fn power_up(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }

        async fn power_down(&mut self) -> Result<(), Self::Error> {
            Ok(())
        }
    }

    /// A pacer that suspends for `pending_polls` polls before completing,
    /// standing in for a timer that has not expired yet.
    struct CountingPacer {
        pending_polls: u32,
        waits: u32,
        resets: u32,
    }

    impl CountingPacer {
        fn new(pending_polls: u32) -> Self {
            Self {
                pending_polls,
                waits: 0,
                resets: 0,
            }
        }
    }

    impl Pacer for CountingPacer {
        async fn wait_next(&mut self) {
            let mut remaining = self.pending_polls;
            core::future::poll_fn(move |cx| {
                if remaining == 0 {
                    Poll::Ready(())
                } else {
                    remaining -= 1;
                    // A real timer wakes on expiry; wake immediately so a
                    // single-poll test driver makes progress.
                    cx.waker().wake_by_ref();
                    Poll::Pending
                }
            })
            .await;
            self.waits += 1;
        }

        fn reset(&mut self) {
            self.resets += 1;
        }
    }

    fn noop_waker() -> Waker {
        fn noop(_: *const ()) {}
        fn clone(_: *const ()) -> RawWaker {
            RawWaker::new(core::ptr::null(), &VTABLE)
        }
        static VTABLE: RawWakerVTable = RawWakerVTable::new(clone, noop, noop, noop);
        // SAFETY: the vtable's functions are all no-ops over a null pointer that
        // is never dereferenced.
        unsafe { Waker::from_raw(RawWaker::new(core::ptr::null(), &VTABLE)) }
    }

    /// Drive a future to completion, returning how many polls it took.
    fn poll_to_completion<F: Future>(future: F) -> (F::Output, u32) {
        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let mut future = pin!(future);
        let mut polls = 0;
        loop {
            polls += 1;
            if let Poll::Ready(output) = future.as_mut().poll(&mut cx) {
                return (output, polls);
            }
            assert!(polls < 1000, "future did not complete");
        }
    }

    /// The invariant that broke on hardware.
    ///
    /// `read_raw` must suspend before returning a sample. If it can complete on
    /// its first poll the measurement loop never yields, and on a cooperative
    /// executor every other task — BLE included — is starved forever.
    #[test]
    fn read_raw_always_suspends_before_returning_a_sample() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(1));

        let waker = noop_waker();
        let mut cx = Context::from_waker(&waker);
        let mut future = pin!(cell.read_raw());

        assert!(
            future.as_mut().poll(&mut cx).is_pending(),
            "read_raw completed without yielding: the measurement loop would spin \
             and starve every other task on the executor"
        );
    }

    /// The bare mock is the thing that must never be used unpaced. Pin the
    /// property that makes it dangerous, so that if it ever grows its own
    /// suspension point the wrapper can be reconsidered deliberately rather than
    /// by accident.
    #[test]
    fn an_unpaced_instant_cell_completes_on_the_first_poll() {
        let mut cell = InstantCell::default();
        let (result, polls) = poll_to_completion(cell.read_raw());

        assert_eq!(result, Ok(1));
        assert_eq!(
            polls, 1,
            "an instantaneous cell completes immediately — this is exactly why it \
             must be wrapped in Paced before the measurement loop drives it"
        );
    }

    /// One pacer wait per sample: not zero (a spin) and not several (a rate
    /// divided by an integer nobody asked for).
    #[test]
    fn each_sample_costs_exactly_one_pacer_wait() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(1));

        for expected in 1..=10 {
            let (result, _) = poll_to_completion(cell.read_raw());
            assert_eq!(result, Ok(expected));
            assert_eq!(cell.pacer.waits, expected as u32);
        }
    }

    /// The pacer gates the sample, rather than running alongside it: a sample is
    /// only produced once the pacer has completed.
    #[test]
    fn no_sample_is_taken_until_the_pacer_completes() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(3));

        {
            let waker = noop_waker();
            let mut cx = Context::from_waker(&waker);
            let mut future = pin!(cell.read_raw());

            for _ in 0..3 {
                assert!(future.as_mut().poll(&mut cx).is_pending());
            }
            assert!(future.as_mut().poll(&mut cx).is_ready());
        }

        assert_eq!(
            cell.inner.reads, 1,
            "exactly one sample, taken after the wait"
        );
    }

    /// Taring is deliberately *not* paced — it averages a burst and answers a
    /// command, so pacing it would only make the command slower.
    #[test]
    fn burst_operations_are_not_paced() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(1));

        let (result, polls) = poll_to_completion(cell.tare());
        assert_eq!(result, Ok(()));
        assert_eq!(polls, 1);
        assert_eq!(cell.pacer.waits, 0, "tare must not consume a pacer tick");

        let (result, _) = poll_to_completion(cell.perform_calibration());
        assert_eq!(result, Ok(0.0));
        assert_eq!(cell.pacer.waits, 0);
    }

    /// Delegation is not silently dropping calls: calibration and conversion go
    /// through to the wrapped cell unchanged.
    #[test]
    fn calibration_and_conversion_delegate_to_the_inner_cell() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(1));

        assert_eq!(cell.to_kg(42), 42.0);
        assert_eq!(cell.current_calibration_factor(), 1.0);
        assert_eq!(cell.get_calibration_factor(), Ok(1.0));
        assert_eq!(cell.default_calibration_factor(), Ok(()));
        assert!(cell.apply_multi_point_calibration(&[(0.0, 0.0)]));
        assert_eq!(cell.inner().reads, 0);
    }

    /// Starting a run resynchronises the clock *and* tells the cell, in that
    /// order of importance: the pacer is the part that carries stale state
    /// across the gap between runs.
    #[test]
    fn starting_a_run_resets_the_pacer_and_the_cell() {
        let mut cell = Paced::new(InstantCell::default(), CountingPacer::new(1));

        cell.start_run();

        assert_eq!(cell.pacer.resets, 1);
        assert_eq!(cell.inner().starts, 1);
    }

    /// On schedule, deadlines advance by exactly one period — so the rate does
    /// not drift by however long producing each sample took.
    #[test]
    fn deadlines_advance_by_exactly_one_period_when_on_time() {
        let mut schedule = Schedule::new(320, 0);
        assert_eq!(schedule.period_us(), 3125);

        let mut now = 0;
        for expected in 1..=10 {
            let deadline = schedule.next_deadline(now);
            assert_eq!(deadline, expected * 3125);
            // The caller sleeps until the deadline, so that is the next `now`.
            now = deadline;
        }
    }

    /// The regression test for the burst.
    ///
    /// The measurement loop stops polling the pacer between runs, so by the
    /// first sample of a new run the schedule is an entire idle period late. It
    /// must resynchronise, **not** hand back every tick it missed: replaying
    /// them is what dumped 30 s of synthetic samples into the first second of a
    /// run, overran the packet queue and started the run's timeline 30 s from
    /// zero.
    #[test]
    fn a_schedule_that_has_fallen_behind_drops_the_missed_ticks() {
        let mut schedule = Schedule::new(320, 0);

        // 30 s of measurement stopped: 9600 ticks came due, unclaimed.
        let now = 30_000_000;

        for expected in 1..=5 {
            let deadline = schedule.next_deadline(now);
            assert_eq!(
                deadline,
                now + expected * 3125,
                "a deadline that has passed was replayed instead of dropped; the \
                 next run would open with a burst of back-to-back samples"
            );
        }
    }

    /// Every deadline is strictly in the future, at any rate. This is what makes
    /// the caller's wait a real suspension point — the invariant the whole
    /// wrapper exists for.
    #[test]
    fn a_deadline_is_always_strictly_in_the_future() {
        for rate in [40, 80, 90, 250, 320, 1000] {
            let mut schedule = Schedule::new(rate, 0);
            for now in [0, 1, 999_999, 5_000_000, 5_000_001] {
                let deadline = schedule.next_deadline(now);
                assert!(
                    deadline > now,
                    "{rate} Hz produced a deadline of {deadline} us at {now} us, \
                     which would return without suspending"
                );
            }
        }
    }

    /// An explicit reset behaves like the implicit one: one period from now,
    /// with the backlog discarded.
    #[test]
    fn reset_discards_accumulated_lateness() {
        let mut schedule = Schedule::new(80, 0);
        schedule.next_deadline(0);

        schedule.reset(10_000_000);

        assert_eq!(schedule.next_deadline(10_000_000), 10_012_500);
    }
}
