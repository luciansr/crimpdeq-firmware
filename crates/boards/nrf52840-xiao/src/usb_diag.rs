//! USB CDC diagnostics console, panic retention, and factory-bootloader entry.
//!
//! The nRF52840 has no USB Serial/JTAG peripheral, so unlike the ESP32-C3 build
//! there is no free `println!` channel — a bare board with no SWD probe has only
//! its LED, and an LED cannot distinguish "hung in `Softdevice::enable`" from
//! "panicked two lines earlier". This module is the replacement: a CDC-ACM
//! console the application brings up **before** the SoftDevice, so the host can
//! read how far boot actually got.
//!
//! Three facilities, each covering a failure the others cannot:
//!
//! - **Live log lines** ([`crate::diag!`]). Queued from anywhere, drained to the
//!   host when it attaches. The queue survives a host connecting late, so boot
//!   checkpoints are still there when a monitor opens the port seconds later.
//! - **Retained panics.** A panic writes its message into `.uninit` RAM — which
//!   a system reset does not clear — and reboots. The next boot finds it, stays
//!   in **safe mode** (console only, no SoftDevice, no sensors) and prints it.
//!   A hang is caught the same way: boot sets a marker that only a completed
//!   boot clears, so the reset after a hang also lands in safe mode.
//! - **Bootloader entry.** The factory Adafruit/Seeed bootloader boots to DFU
//!   when `POWER.GPREGRET` holds `0x57`. The console sets it and resets on a
//!   `dfu` command or an Arduino-style 1200-baud touch, so flashing needs no
//!   physical double-tap of the reset button.
//!
//! Safe mode is what makes that last point hold under failure: the path that
//! accepts `dfu` does not depend on the SoftDevice, the sensors, or anything
//! else that might be the reason the board is broken.

use core::{
    fmt::{self, Write},
    panic::PanicInfo,
    sync::atomic::{AtomicBool, AtomicU32, Ordering, compiler_fence},
};

use embassy_executor::{SpawnError, Spawner};
use embassy_futures::{
    join::join,
    select::{Either, select},
};
use embassy_nrf::{
    pac,
    usb::{Driver as NrfUsbDriver, vbus_detect::SoftwareVbusDetect},
};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::{
    Builder,
    Config as UsbConfig,
    UsbDevice,
    class::cdc_acm::{CdcAcmClass, State},
    driver::{Driver, EndpointError},
};
use static_cell::StaticCell;

/// Marks a valid retained record. "CRSH" — a power-on reset leaves `.uninit`
/// holding whatever the previous session did, so the record needs a tag.
const RECORD_MAGIC: u32 = 0x4352_5348;
/// A boot that started and has not yet reported success.
const BOOT_IN_PROGRESS: u32 = 0xB007_0001;
/// A boot that reached the end of initialization.
const BOOT_COMPLETE: u32 = 0xB007_0002;
/// Longest retained panic message. Anything past this is truncated rather than
/// dropped: the head of a panic message is the part that names the location.
const PANIC_MESSAGE_CAPACITY: usize = 240;
/// `POWER.GPREGRET` value the factory UF2 bootloader reads as "stay in DFU".
const FACTORY_UF2_DFU_MAGIC: u8 = 0x57;
/// Arduino-compatible touch rate. Opening the port at this rate means "reset
/// into the bootloader", and every nRF52 upload tool on the host speaks it.
const TOUCH_BAUD: u32 = 1200;

/// Longest single log line. Two lines' worth of the widest thing logged (a
/// pipeline summary) with room to spare.
const LINE_CAPACITY: usize = 128;
/// Log lines buffered while no host is attached. Boot emits roughly a dozen, so
/// a monitor that opens the port late still sees the whole startup sequence.
const LOG_DEPTH: usize = 32;

type Line = heapless::String<LINE_CAPACITY>;

/// Concrete USB types, so the Embassy task that owns them is spawnable.
pub type UsbDriver = NrfUsbDriver<'static, &'static SoftwareVbusDetect>;
pub type DiagnosticsDevice = UsbDevice<'static, UsbDriver>;
pub type DiagnosticsClass = CdcAcmClass<'static, UsbDriver>;

static LOGS: Channel<CriticalSectionRawMutex, Line, LOG_DEPTH> = Channel::new();
/// True while a host has the console open. Read by [`wait_for_host`].
static HOST_PRESENT: AtomicBool = AtomicBool::new(false);
/// Log lines discarded because the queue was full and no host was draining it.
static LOGS_DROPPED: AtomicU32 = AtomicU32::new(0);

/// Watchdog period. Long enough that no legitimate startup step approaches it —
/// the whole boot is milliseconds, and the longest deliberate wait is the 3 s
/// window for a host to attach — and short enough that a hung board is back in
/// a usable state before anyone gives up on it.
const WATCHDOG_SECONDS: u32 = 30;
/// The watchdog counts at 32.768 kHz.
const WATCHDOG_TICKS: u32 = WATCHDOG_SECONDS * 32_768;

/// Why this boot is running the console instead of the application.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SafeModeReason {
    /// The previous boot panicked; its message is in the retained record.
    Panic,
    /// The previous boot never reported completing initialization.
    Hang,
    /// The watchdog fired: the previous boot stopped executing entirely.
    Watchdog,
}

/// How far the last boot got. Retained across a reset, so a boot that hangs
/// hard enough to take the console with it still says where it stopped.
///
/// Numbered rather than named because the value has to survive into an image
/// that may not share this one's string addresses.
///
/// **The values must follow the boot order**, because that is the only thing
/// that makes "reached stage N" mean "got at least this far". They stopped
/// doing so once USB moved after the controller: the sequence ran 1, 2, 4, 5,
/// 3, 6, 7, 8, and `describe()` then explained stage 3 as "before enabling the
/// SoftDevice" when the controller was already up. That sentence cost a session
/// an hour of chasing a BLE failure that had not happened. If you reorder the
/// boot sequence, reorder this with it.
///
/// The two controller stages were called `SoftdeviceEnabling`/`SoftdeviceEnabled`
/// from the S140 attempt. Nothing enables a SoftDevice any more — `nrf-sdc`
/// links Nordic's controller as a static library — so they are named for what
/// they now bracket.
///
/// One transitional wrinkle: the retained record and the flash journal store
/// this as a bare `u8`, so the first boot after upgrading past this change
/// reports the *previous* boot's stage under the new numbering. It is wrong
/// once, then correct.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Stage {
    Reset = 0,
    HalInit = 1,
    Identity = 2,
    ControllerInit = 3,
    ControllerReady = 4,
    GattRegistered = 5,
    UsbStarted = 6,
    HostWindow = 7,
    SensorsInit = 8,
    SensorsReady = 9,
    TasksSpawned = 10,
    // 11 was `LedStarted`, removed. It was set unconditionally on the line after
    // `TasksSpawned`, with nothing in between, so it could never be the stage a
    // boot stopped at for any reason `TasksSpawned` did not already cover — and
    // its description claimed the advertising loop had been reached. A checkpoint
    // that cannot distinguish anything is worse than no checkpoint, because it is
    // read as if it can. This repo has lost a session to exactly that.
    //
    // The number is left retired rather than reused: the retained record and the
    // flash journal store a bare `u8`, and shifting `Advertising` down would make
    // the first boot after an upgrade misreport the previous one.
    Advertising = 12,
}

impl Stage {
    fn from_bits(bits: u8) -> Self {
        match bits {
            1 => Self::HalInit,
            2 => Self::Identity,
            3 => Self::ControllerInit,
            4 => Self::ControllerReady,
            5 => Self::GattRegistered,
            6 => Self::UsbStarted,
            7 => Self::HostWindow,
            8 => Self::SensorsInit,
            9 => Self::SensorsReady,
            // 11 is the retired `LedStarted`. Decoded as `TasksSpawned` rather
            // than falling through to `Reset`, so a record written by an older
            // firmware still describes something true instead of claiming the
            // board died before the HAL came up.
            10 | 11 => Self::TasksSpawned,
            12 => Self::Advertising,
            _ => Self::Reset,
        }
    }

    /// What the firmware was doing when it stopped here.
    ///
    /// Each string names what runs *after* the checkpoint, because a recorded
    /// stage means "reached this, then stopped" — so the useful thing to print
    /// is what it stopped inside, not what it had already finished.
    pub fn describe(self) -> &'static str {
        match self {
            Self::Reset => "before the HAL was initialized",
            Self::HalInit => "in embassy_nrf::init (clocks, GPIO, time driver)",
            Self::Identity => "resolving the device identity",
            Self::ControllerInit => "bringing up MPSL and the SoftDevice Controller",
            Self::ControllerReady => "building the TrouBLE stack and GATT server",
            Self::GattRegistered => "starting the USB console",
            Self::UsbStarted => "reporting boot state, waiting for a console host",
            Self::HostWindow => "initializing the sensor and battery ADC",
            Self::SensorsInit => "finishing sensor and battery ADC setup",
            Self::SensorsReady => "spawning the measurement, battery and sleep tasks",
            Self::TasksSpawned => "entering the advertising loop",
            Self::Advertising => "running normally",
        }
    }
}

/// What [`begin_boot`] decided this reset should do.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum BootDecision {
    /// Boot the application normally.
    Normal,
    /// Run the console only. Do not touch the SoftDevice or the sensors.
    SafeMode(SafeModeReason),
    /// The previous boot failed, but nobody is attached to diagnose it, so boot
    /// the application normally anyway.
    ///
    /// Safe mode only helps when a host can reach the console: it parks the
    /// board without BLE until someone sends `clear` or `dfu`. On a device in
    /// use — running on its battery, or built without `usb-diag` — that turned a
    /// single panic into a board that looked dead, and pressing reset did not
    /// help because the retained record survives a pin reset. Only removing all
    /// power recovered it. A device nobody is debugging should retry instead.
    Recovered(SafeModeReason),
}

#[repr(C, align(4))]
struct RetainedRecord {
    magic: u32,
    boot_state: u32,
    len: u16,
    has_panic: u16,
    /// Furthest [`Stage`] the current boot reached.
    stage: u8,
    /// [`Stage`] the previous boot reached, preserved for reporting.
    previous_stage: u8,
    _reserved: u16,
    message: [u8; PANIC_MESSAGE_CAPACITY],
}

// `.uninit` is NOLOAD in cortex-m-rt's linker script, so this is never zeroed at
// startup and survives a system reset. The factory bootloader and S140 both live
// below `0x20010000`, which is where `memory.x` starts application RAM, so
// neither overwrites it while the board is in DFU.
#[unsafe(link_section = ".uninit.crimpdeq_diag")]
static mut RETAINED: RetainedRecord = RetainedRecord {
    magic: 0,
    boot_state: 0,
    len: 0,
    has_panic: 0,
    stage: 0,
    previous_stage: 0,
    _reserved: 0,
    message: [0; PANIC_MESSAGE_CAPACITY],
};

fn record() -> *mut RetainedRecord {
    &raw mut RETAINED
}

/// Discard the retained record. Used when it is stale or unrecognised.
fn reset_record() {
    // SAFETY: the retained record is only touched from `main`'s boot sequence
    // (single-threaded, before any task runs) and from the panic handler with
    // interrupts disabled.
    unsafe {
        let record = record();
        (*record).magic = RECORD_MAGIC;
        (*record).boot_state = 0;
        (*record).len = 0;
        (*record).has_panic = 0;
        (*record).stage = 0;
        (*record).previous_stage = 0;
    }
    compiler_fence(Ordering::SeqCst);
}

/// Start the hardware watchdog before anything that can hang.
///
/// This runs *before* `embassy_nrf::init`, because a spin inside it — waiting
/// on a crystal that does not start, say — leaves no executor to rescue the
/// board with. The watchdog is the only mechanism that survives that, and
/// `RESETREAS.DOG` on the next boot is what turns "the board went quiet" into
/// "the board stopped executing at stage N".
///
/// Not stoppable once started, by design of the peripheral. It is fed by
/// [`feed_watchdog`] from a task, and by safe mode's own loop.
pub fn arm_boot_watchdog() {
    // The watchdog counts from LFCLK, which is **not running at reset**. Start
    // it here or the watchdog is decorative: its counter never advances, it
    // never fires, and a hung board stays hung — which is exactly what happened
    // when this was left to `embassy_nrf::init`, because the hang being guarded
    // against can be *inside* that call, before it starts any clock.
    //
    // The internal RC source specifically, never the crystal: a crystal that
    // does not start is one of the things this is here to survive. And no wait
    // for `EVENTS_LFCLKSTARTED` — a spin here would be the same bug again. The
    // RC takes ~600 µs; the watchdog simply does not begin counting until then.
    let clock = pac::CLOCK;
    clock
        .lfclksrc()
        .write(|source| source.set_src(pac::clock::vals::Lfclksrc::Rc));
    clock.tasks_lfclkstart().write_value(1);

    let wdt = pac::WDT;
    // Already running (a soft reset does not stop it): leave it alone. Writing
    // CRV while it runs is ignored anyway.
    if wdt.runstatus().read().runstatus() {
        return;
    }
    wdt.crv().write_value(WATCHDOG_TICKS);
    // Keep counting while the CPU sleeps — embassy idles in WFE almost all the
    // time, so a paused watchdog would never fire. Keep it paused under a
    // debugger, so a breakpoint is not a reset.
    wdt.config().write(|config| {
        config.set_sleep(pac::wdt::vals::Sleep::Run);
        config.set_halt(pac::wdt::vals::Halt::Pause);
    });
    // Reload request register 0 is the only one enabled, so one write feeds it.
    wdt.rren().write(|rren| rren.set_rr(0, true));
    wdt.tasks_start().write_value(1);
}

/// Boot journal: the diagnostic of last resort, written to flash.
///
/// Every other channel in this module needs something to work. The console
/// needs USB, which needs interrupts. The retained RAM record needs a later
/// boot to read it out — over USB. When the failure is upstream of all of
/// that, the board is silent and nothing explains why.
///
/// Flash is the exception. Writing it needs only the NVMC peripheral and a
/// busy-wait, both available before the SoftDevice exists, and the factory
/// bootloader publishes the whole region back to the host as `CURRENT.UF2` on
/// its mass-storage volume. So a boot writes out what the *previous* boot
/// managed to record in RAM, and the host reads it off a USB drive — no probe,
/// no working application, no interrupts.
///
/// `0xE9000` is the last page `CURRENT.UF2` covers (it spans `0x01000..0xEA000`)
/// and `memory.x` keeps the application clear of it.
pub mod journal {
    use super::*;

    /// Reserved page, inside the region the bootloader publishes.
    const PAGE: u32 = 0x000E_9000;
    /// "JRNL" — the page is erased flash (all ones) until a boot writes it.
    const MAGIC: u32 = 0x4A52_4E4C;
    /// Words before the message body.
    const HEADER_WORDS: usize = 8;

    fn nvmc_wait() {
        while !pac::NVMC.ready().read().ready() {}
    }

    /// Record the previous boot's outcome, replacing whatever was there.
    ///
    /// Must be called before the SoftDevice is enabled: after that `NVMC` is
    /// SoftDevice-owned and a direct write is silently dropped.
    pub fn write_previous_boot() {
        let reason = reset_reason();
        let stage = previous_stage() as u32;
        let message = crash_report().unwrap_or("");
        let message = message.as_bytes();
        let length = message.len().min(PANIC_MESSAGE_CAPACITY);

        let nvmc = pac::NVMC;
        nvmc.config()
            .write(|config| config.set_wen(pac::nvmc::vals::Wen::Een));
        nvmc_wait();
        nvmc.erasepage().write_value(PAGE);
        nvmc_wait();

        nvmc.config()
            .write(|config| config.set_wen(pac::nvmc::vals::Wen::Wen));
        nvmc_wait();

        let reason_bits = (reason.pin as u32)
            | (reason.watchdog as u32) << 1
            | (reason.soft as u32) << 2
            | (reason.lockup as u32) << 3
            | (reason.off as u32) << 4;
        // SAFETY: the boot state is only read here, from `main`, before tasks.
        let boot_state = unsafe { (*record()).boot_state };

        let header = [
            MAGIC,
            reason_bits,
            stage,
            boot_state,
            crash_report().is_some() as u32,
            length as u32,
            0,
            0,
        ];
        for (index, word) in header.iter().enumerate() {
            write_word(index, *word);
        }

        // Little-endian words, zero-padded: flash is written a word at a time.
        for (index, chunk) in (HEADER_WORDS..).zip(message[..length].chunks(4)) {
            let mut word = [0u8; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            write_word(index, u32::from_le_bytes(word));
        }

        nvmc.config().write(|config| {
            config.set_wen(pac::nvmc::vals::Wen::Ren);
        });
        nvmc_wait();
    }

    fn write_word(index: usize, value: u32) {
        // SAFETY: `index` is bounded by the header plus the message capacity,
        // which together are far inside one 4 KiB page.
        unsafe {
            core::ptr::write_volatile((PAGE as *mut u32).add(index), value);
        }
        nvmc_wait();
    }
}

/// Start the high-frequency crystal, waiting a bounded time for it.
///
/// USBD cannot run from the internal oscillator, so the console needs HFXO
/// before the SoftDevice exists to request it. The wait is bounded on purpose:
/// `embassy_nrf::init`'s equivalent is `while events_hfclkstarted == 0 {}`,
/// which is an unbreakable hang if the crystal never starts — exactly the
/// failure this module is supposed to report rather than become.
///
/// Returns whether the crystal actually started.
pub fn start_hfxo() -> bool {
    let clock = pac::CLOCK;
    clock.events_hfclkstarted().write_value(0);
    clock.tasks_hfclkstart().write_value(1);
    // The datasheet quotes ~360 µs. At 64 MHz this is roughly 30 ms of slack.
    for _ in 0..500_000u32 {
        if clock.events_hfclkstarted().read() != 0 {
            return true;
        }
        cortex_m::asm::nop();
    }
    false
}

/// Feed the watchdog. Cheap; call it far more often than strictly needed.
pub fn feed_watchdog() {
    pac::WDT
        .rr(0)
        .write(|reload| reload.set_rr(pac::wdt::vals::Rr::Reload));
}

/// Why the chip last reset.
#[derive(Clone, Copy, Default)]
pub struct ResetReason {
    pub pin: bool,
    pub watchdog: bool,
    pub soft: bool,
    pub lockup: bool,
    /// Woken from System OFF. Nothing here reads it, but a reset with no bit
    /// set at all is a power-on, and telling those apart matters.
    pub off: bool,
}

impl ResetReason {
    /// One word for a log line.
    pub fn describe(self) -> &'static str {
        if self.watchdog {
            "watchdog"
        } else if self.lockup {
            "cpu-lockup"
        } else if self.pin {
            "reset-pin"
        } else if self.soft {
            "software"
        } else if self.off {
            "wake-from-system-off"
        } else {
            "power-on"
        }
    }
}

/// The reason recorded by [`begin_boot`], for logging after USB is up.
static RESET_REASON: critical_section::Mutex<core::cell::Cell<ResetReason>> =
    critical_section::Mutex::new(core::cell::Cell::new(ResetReason {
        pin: false,
        watchdog: false,
        soft: false,
        lockup: false,
        off: false,
    }));

/// Why the chip last reset, as classified during [`begin_boot`].
pub fn reset_reason() -> ResetReason {
    critical_section::with(|cs| RESET_REASON.borrow(cs).get())
}

/// Read and clear `POWER.RESETREAS`.
fn take_reset_reason() -> ResetReason {
    let register = pac::POWER.resetreas();
    let value = register.read();
    let reason = ResetReason {
        pin: value.resetpin(),
        watchdog: value.dog(),
        soft: value.sreq(),
        lockup: value.lockup(),
        off: value.off(),
    };
    // The register accumulates until cleared by writing the bits back, so a
    // stale bit would misattribute every later reset.
    register.write_value(value);
    reason
}

/// Classify this reset and arm hang detection for the boot about to run.
///
/// Must be called once, early in `main`, before anything that can panic or hang.
/// The marker it writes is cleared only by [`boot_completed`], so a boot that
/// never gets there is reported as a hang after the next reset.
pub fn begin_boot() -> BootDecision {
    let reason = take_reset_reason();
    critical_section::with(|cs| RESET_REASON.borrow(cs).set(reason));

    let record = record();
    // SAFETY: called from `main` before any task is spawned.
    let (magic, boot_state, has_panic, stage) = unsafe {
        (
            (*record).magic,
            (*record).boot_state,
            (*record).has_panic,
            (*record).stage,
        )
    };

    let decision = if magic != RECORD_MAGIC {
        // Power-on reset, or the first boot of this firmware. `.uninit` holds
        // garbage; treat it as a clean start rather than trusting it.
        reset_record();
        BootDecision::Normal
    } else if has_panic != 0 {
        BootDecision::SafeMode(SafeModeReason::Panic)
    } else if reason.watchdog {
        // The watchdog is only armed during a boot that has not completed, so
        // this means execution stopped outright — the case an in-firmware
        // check can never catch, because nothing was running to check.
        BootDecision::SafeMode(SafeModeReason::Watchdog)
    } else if boot_state == BOOT_IN_PROGRESS {
        BootDecision::SafeMode(SafeModeReason::Hang)
    } else {
        BootDecision::Normal
    };

    // Safe mode is for a board on a bench with a host to talk to. Without the
    // console compiled in, or without USB power, nothing can ever send `clear`,
    // so park only when both are present. The record is left intact so this
    // boot's journal still captures what went wrong; `boot_completed` clears
    // the panic once the retry has succeeded.
    let decision = match decision {
        BootDecision::SafeMode(reason) if !cfg!(feature = "usb-diag") || !read_vbus().0 => {
            BootDecision::Recovered(reason)
        }
        other => other,
    };

    // SAFETY: as above.
    unsafe {
        (*record).magic = RECORD_MAGIC;
        (*record).boot_state = BOOT_IN_PROGRESS;
        (*record).previous_stage = stage;
        (*record).stage = Stage::Reset as u8;
    }
    compiler_fence(Ordering::SeqCst);
    decision
}

/// Record how far this boot has got, for the next boot to report if this one
/// stops here.
pub fn set_stage(stage: Stage) {
    // SAFETY: called from `main`'s boot sequence only.
    unsafe {
        (*record()).stage = stage as u8;
    }
    compiler_fence(Ordering::SeqCst);
}

/// The stage the previous boot reached before it stopped.
pub fn previous_stage() -> Stage {
    // SAFETY: read-only access to a single byte.
    Stage::from_bits(unsafe { (*record()).previous_stage })
}

/// Record that initialization finished, disarming hang detection.
pub fn boot_completed() {
    // SAFETY: called from `main` once initialization is complete.
    unsafe {
        (*record()).boot_state = BOOT_COMPLETE;
        // A panic that led to `BootDecision::Recovered` has been retried
        // successfully and journaled; leaving it set would send the next reset
        // with USB attached into safe mode over a failure already survived.
        (*record()).has_panic = 0;
    }
    compiler_fence(Ordering::SeqCst);
    disarm_bootloader_on_reset();
}

/// Make the *next* reset land in the factory bootloader.
///
/// Armed at the top of `main` and cleared by [`boot_completed`], so it is only
/// in force while the board might be about to fail. The effect is that a board
/// which never finishes booting needs a **single** reset press to become
/// flashable rather than a double-tap — and, combined with the watchdog,
/// usually none at all, because the watchdog's own reset lands there too.
///
/// A board that boots successfully clears it within milliseconds, so a normal
/// power cycle behaves normally.
pub fn arm_bootloader_on_reset() {
    set_gpregret(FACTORY_UF2_DFU_MAGIC);
}

/// Cancel [`arm_bootloader_on_reset`].
pub fn disarm_bootloader_on_reset() {
    set_gpregret(0);
}

/// `GPREGRET` is an ordinary register again, with no SoftDevice arbitrating it.
fn set_gpregret(value: u8) {
    pac::POWER
        .gpregret()
        .write(|register| register.set_gpregret(value));
}

/// The retained panic message, if the previous boot left one.
pub fn crash_report() -> Option<&'static str> {
    let record = record();
    // SAFETY: read-only access to a record whose length is clamped on write.
    unsafe {
        if (*record).magic != RECORD_MAGIC || (*record).has_panic == 0 {
            return None;
        }
        let len = ((*record).len as usize).min(PANIC_MESSAGE_CAPACITY);
        // Build the slice from a raw pointer: indexing through the pointer
        // would autoref the array, which is a reference into `.uninit`.
        let message = (&raw const (*record).message).cast::<u8>();
        core::str::from_utf8(core::slice::from_raw_parts(message, len)).ok()
    }
}

/// Clear a retained panic so the next boot runs the application again.
pub fn clear_crash() {
    // SAFETY: as `reset_record`.
    unsafe {
        (*record()).has_panic = 0;
        (*record()).len = 0;
    }
    compiler_fence(Ordering::SeqCst);
}

struct PanicWriter {
    record: *mut RetainedRecord,
    len: usize,
}

impl Write for PanicWriter {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let remaining = PANIC_MESSAGE_CAPACITY.saturating_sub(self.len);
        let count = remaining.min(text.len());
        if count != 0 {
            // SAFETY: the panic handler has exclusive access after interrupts
            // are disabled, and `count` is bounded by the record capacity.
            unsafe {
                core::ptr::copy_nonoverlapping(
                    text.as_ptr(),
                    (*self.record).message.as_mut_ptr().add(self.len),
                    count,
                );
            }
            self.len += count;
        }
        Ok(())
    }
}

/// Store a panic for the next boot to report, then reset.
///
/// Resetting rather than spinning is deliberate: a spinning panic handler looks
/// exactly like a hang from outside, and takes USB down with it. Coming back up
/// in safe mode means the message reaches a host that was not even attached when
/// the panic happened.
pub fn retain_panic_and_reset(info: &PanicInfo<'_>) -> ! {
    retain_and_reset(format_args!("{info}"))
}

/// Retain a CPU fault the same way a panic is retained.
///
/// Without this, a fault before `main` — a bad vector table, a stack pointer
/// outside RAM, an unaligned access during startup — lands in cortex-m-rt's
/// default handler, which is an infinite loop. From the outside that is a board
/// that does nothing at all: no LED, no USB, no BLE, and no watchdog either,
/// because nothing has started one yet. Turning it into a reset is what makes
/// it reportable.
pub fn retain_fault_and_reset(args: fmt::Arguments<'_>) -> ! {
    retain_and_reset(args)
}

fn retain_and_reset(args: fmt::Arguments<'_>) -> ! {
    cortex_m::interrupt::disable();

    let record = record();
    // Invalidate first, so a reset landing in the middle of this write cannot
    // present a half-written message as a valid record.
    // SAFETY: interrupts are disabled; nothing else can touch the record.
    unsafe {
        (*record).magic = 0;
        (*record).has_panic = 0;
        (*record).len = 0;
    }
    compiler_fence(Ordering::SeqCst);

    let mut writer = PanicWriter { record, len: 0 };
    let _ = writer.write_fmt(args);

    // SAFETY: as above.
    unsafe {
        (*record).len = writer.len as u16;
        (*record).has_panic = 1;
        // Leave the boot marker clear: the panic is the more specific diagnosis
        // and reporting it as a hang as well would be misleading.
        (*record).boot_state = BOOT_COMPLETE;
    }
    compiler_fence(Ordering::SeqCst);
    // SAFETY: as above.
    unsafe {
        (*record).magic = RECORD_MAGIC;
    }
    compiler_fence(Ordering::SeqCst);

    cortex_m::peripheral::SCB::sys_reset()
}

/// Queue a formatted line for the console. Use [`crate::diag!`] rather than
/// calling this directly.
pub fn log_fmt(args: fmt::Arguments<'_>) {
    let mut line = Line::new();
    // Milliseconds since boot. The gap between two checkpoints is usually the
    // whole diagnosis — a stage that takes 4 s did not fail, it waited.
    let _ = write!(&mut line, "[{:>7}] ", Instant::now().as_millis());
    // A line longer than the buffer is truncated, not dropped: `heapless`
    // reports the error and keeps what fit.
    let _ = line.write_fmt(args);

    if LOGS.try_send(line).is_err() {
        // Full, and nothing is draining it. Drop the oldest so the newest line
        // still lands — a stalled boot's last line is the one that matters.
        let _ = LOGS.try_receive();
        LOGS_DROPPED.fetch_add(1, Ordering::Relaxed);
    }
}

/// Emit a diagnostics line over USB CDC.
///
/// Formats like `println!`. Costs a queue push when no host is attached, so it
/// is safe on any path that is not timing-critical.
#[cfg(feature = "usb-diag")]
#[macro_export]
macro_rules! diag {
    ($($arg:tt)*) => {
        $crate::usb_diag::log_fmt(::core::format_args!($($arg)*))
    };
}

/// No-op stand-in when the console is compiled out. Still type-checks its
/// arguments, so a `diag!` cannot rot in a build that does not use it.
#[cfg(not(feature = "usb-diag"))]
#[macro_export]
macro_rules! diag {
    ($($arg:tt)*) => {{
        let _ = ::core::format_args!($($arg)*);
    }};
}

/// Wait until a host opens the console, or `timeout` elapses.
///
/// Called before the SoftDevice is enabled so the pre-SoftDevice checkpoints
/// reach the host even if that call never returns. Returns whether a host
/// actually attached; boot continues either way, because a board on a bench
/// power supply must still come up with nothing listening.
pub async fn wait_for_host(timeout: Duration) -> bool {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        if HOST_PRESENT.load(Ordering::Relaxed) {
            return true;
        }
        Timer::after(Duration::from_millis(20)).await;
    }
    HOST_PRESENT.load(Ordering::Relaxed)
}

/// Give the console task time to drain the queue before a call that may not
/// return. Cheap insurance ahead of `Softdevice::enable`.
pub async fn flush() {
    for _ in 0..20 {
        if LOGS.is_empty() {
            break;
        }
        Timer::after(Duration::from_millis(10)).await;
    }
    Timer::after(Duration::from_millis(10)).await;
}

/// Read VBUS state straight from `POWER`.
pub fn read_vbus() -> (bool, bool) {
    let status = pac::POWER.usbregstatus().read();
    (status.vbusdetect(), status.outputrdy())
}

/// Track `POWER.USBREGSTATUS` and keep the VBUS detector in step with it.
///
/// Seeding the detector once at boot is not enough. Embassy's USB bus waits for
/// `SoftwareVbusDetect::ready()` before it will power up, and nothing calls
/// that until a transition is observed. If the regulator's output had not
/// settled at the instant of that one read — a real possibility on the reset
/// following a DFU upload — the read latches `ready = false`, the bus never
/// comes up, and the device enumerates *nothing*: no console, and no clue why.
///
/// Under the SoftDevice this had to stop polling and hand over to SoC events,
/// because `POWER` became restricted. It no longer does, so this just runs.
#[embassy_executor::task]
pub async fn vbus_poll_task(vbus: &'static SoftwareVbusDetect, initial: (bool, bool)) {
    let (mut detected_seen, mut ready_seen) = initial;
    loop {
        let (detected, ready) = read_vbus();
        if detected != detected_seen {
            vbus.detected(detected);
            detected_seen = detected;
            // `detected()` clears the ready flag, so it has to be re-reported.
            ready_seen = false;
        }
        if detected && ready && !ready_seen {
            vbus.ready();
            ready_seen = true;
        }

        Timer::after(Duration::from_millis(50)).await;
    }
}

/// [`vbus_poll_task`] for the application, which also owns USBD's crystal.
///
/// Requests HFXO from MPSL when USB power appears and releases it when USB
/// power goes, so the diagnostics console costs next to nothing on battery. Starts
/// from "no VBUS" and reports `initial` on its first pass, so the crystal is
/// always running before USBD is told it may power up.
#[embassy_executor::task]
pub async fn usb_power_task(
    vbus: &'static SoftwareVbusDetect,
    mpsl: &'static nrf_mpsl::MultiprotocolServiceLayer<'static>,
    initial: (bool, bool),
) {
    let (mut detected_seen, mut ready_seen) = (false, false);
    // Held only while USB power is present. See `hold_hfclk_while_powered`.
    let mut hfclk: Option<nrf_mpsl::Hfclk> = None;
    let mut first = true;
    loop {
        let (detected, ready) = if first { initial } else { read_vbus() };
        first = false;

        if detected != detected_seen {
            if detected && hfclk.is_none() {
                // The crystal first: USBD powers up as soon as it is told VBUS
                // is ready, and it cannot run from the RC oscillator.
                hfclk = hold_hfclk_while_powered(mpsl).await;
            }
            vbus.detected(detected);
            if !detected {
                // Unplugged: release the crystal so MPSL can stop it between
                // radio events. This is what makes `usb-diag` free on battery.
                drop(hfclk.take());
            }
            detected_seen = detected;
            // `detected()` clears the ready flag, so it has to be re-reported.
            ready_seen = false;
        }
        if detected && ready && !ready_seen {
            vbus.ready();
            ready_seen = true;
        }

        Timer::after(Duration::from_millis(50)).await;
    }
}

/// Build the USB device and start the console task.
///
/// The caller owns interrupt binding (and therefore the `Irqs` struct), so it
/// constructs the driver and hands it over.
pub fn start(spawner: Spawner, driver: UsbDriver, serial: &'static str) -> Result<(), SpawnError> {
    // pid.codes 0x1209/0x0001 is the allocation for in-development devices.
    // Windows 10 and later bind usbser.sys to a CDC-ACM interface by class, so
    // no driver install is needed for the console to appear as a COM port.
    let mut config = UsbConfig::new(0x1209, 0x0001);
    config.manufacturer = Some("Crimpdeq");
    config.product = Some("Crimpdeq Diagnostics");
    config.serial_number = Some(serial);
    config.max_power = 100;
    config.max_packet_size_0 = 64;
    // Required by the USB-IF ECN on interface association descriptors, which a
    // CDC-ACM function needs to enumerate as a composite device on Windows.
    config.device_class = 0xEF;
    config.device_sub_class = 0x02;
    config.device_protocol = 0x01;
    config.composite_with_iads = true;

    static CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUFFER: StaticCell<[u8; 128]> = StaticCell::new();
    static CDC_STATE: StaticCell<State> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        config,
        CONFIG_DESCRIPTOR.init([0; 256]),
        BOS_DESCRIPTOR.init([0; 256]),
        MSOS_DESCRIPTOR.init([0; 256]),
        CONTROL_BUFFER.init([0; 128]),
    );
    let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), 64);
    let device = builder.build();

    spawner.spawn(task(device, class)?);
    Ok(())
}

/// Request the high-frequency crystal for USBD, and wait until it runs.
///
/// USBD cannot run from the internal oscillator, and MPSL stops HFXO whenever
/// the radio is idle — which would take the console down at exactly the moments
/// worth watching. MPSL owns the clock, so this goes through its request API
/// rather than poking `CLOCK` behind its back.
///
/// The guard is held by [`usb_power_task`] **only while USB power is present**.
/// It used to be leaked at boot and held forever, which kept HFXO running on
/// battery too — by far the largest avoidable draw in the image, and the reason
/// `usb-diag` could not ship. With no cable there is no host to talk to, so the
/// crystal is released and the console is close to free to leave compiled in.
async fn hold_hfclk_while_powered(
    mpsl: &'static nrf_mpsl::MultiprotocolServiceLayer<'static>,
) -> Option<nrf_mpsl::Hfclk> {
    match mpsl.request_hfclk().await {
        Ok(guard) => {
            if let Err(error) = nrf_mpsl::Hfclk::wait().await {
                crate::diag!("usb: hfclk did not start ({:?})", error);
            }
            Some(guard)
        }
        Err(error) => {
            crate::diag!("usb: hfclk request failed ({:?})", error);
            None
        }
    }
}

/// Hold the high-frequency crystal on for USBD, for as long as the guard lives.
///
/// USBD cannot run from the internal oscillator, and MPSL stops HFXO whenever
/// the radio is idle — which would take the console down at exactly the moments
/// worth watching. MPSL owns the clock now, so this goes through its request
/// API rather than poking `CLOCK` behind its back. The guard is deliberately
/// leaked: the console is wanted for the life of the program.
///
/// Bench binaries only. The application uses [`usb_power_task`], which holds
/// the crystal only while USB power is present.
pub async fn hold_hfclk_for_usb(mpsl: &'static nrf_mpsl::MultiprotocolServiceLayer<'static>) {
    match mpsl.request_hfclk().await {
        Ok(guard) => core::mem::forget(guard),
        Err(error) => crate::diag!("usb: hfclk request failed ({:?})", error),
    }
}

/// Feed the watchdog for the rest of the program's life.
///
/// Deliberately its own task at the executor's mercy: if the executor stops
/// running — starved by a spin in another task, deadlocked, or stopped
/// outright — this stops feeding and the board resets rather than going quiet.
/// That is the failure the HIL suite was built for once already.
#[embassy_executor::task]
pub async fn watchdog_task() -> ! {
    loop {
        feed_watchdog();
        Timer::after(Duration::from_secs(1)).await;
    }
}

/// Wait in safe mode for a host, and park in the bootloader if none arrives.
///
/// The point of the fallback: safe mode is reached because something is wrong,
/// and if what is wrong also broke USB then the console cannot be the way out.
/// A board sitting in the factory bootloader is one the flashing tool can
/// reach with no button press, which is strictly better than a board sitting
/// hung. Only ever entered with USB power present, so a battery-powered device
/// cannot park itself in DFU in a drawer.
pub async fn safe_mode_bootloader_fallback(timeout: Duration) {
    let deadline = Instant::now() + timeout;
    while Instant::now() < deadline {
        feed_watchdog();
        if HOST_PRESENT.load(Ordering::Relaxed) {
            return;
        }
        Timer::after(Duration::from_millis(100)).await;
    }

    let (vbus, _) = read_vbus();
    if !vbus {
        return;
    }
    enter_factory_dfu();
}

/// Reset into the factory bootloader's DFU mode.
pub fn enter_bootloader() -> ! {
    enter_factory_dfu()
}

#[embassy_executor::task]
async fn task(mut device: DiagnosticsDevice, class: DiagnosticsClass) -> ! {
    join(device.run(), console(class)).await;
    // `UsbDevice::run` and `console` both diverge; this is unreachable.
    loop {
        Timer::after(Duration::from_secs(1)).await;
    }
}

async fn console(mut class: DiagnosticsClass) -> ! {
    loop {
        // Poll rather than `wait_connection()`: a 1200-baud touch must be
        // honoured even from a tool that never raises DTR, and `dtr()` takes
        // `&self` so it can be checked alongside the line coding.
        loop {
            if class.line_coding().data_rate() == TOUCH_BAUD {
                enter_factory_dfu();
            }
            if class.dtr() {
                break;
            }
            Timer::after(Duration::from_millis(20)).await;
        }

        HOST_PRESENT.store(true, Ordering::Relaxed);
        let _ = console_session(&mut class).await;
        HOST_PRESENT.store(false, Ordering::Relaxed);
    }
}

async fn console_session<D: Driver<'static>>(
    class: &mut CdcAcmClass<'static, D>,
) -> Result<(), EndpointError> {
    write_line(class, b"=== CRIMPDEQ USB DIAGNOSTICS ===").await?;
    write_line(class, b"commands: dfu | clear | reset | help").await?;
    if let Some(report) = crash_report() {
        write_bytes(class, b"PANIC: ").await?;
        write_bytes(class, report.as_bytes()).await?;
        write_bytes(class, b"\r\n").await?;
    }

    let mut packet = [0u8; 64];
    let mut command: heapless::Vec<u8, 64> = heapless::Vec::new();
    loop {
        while let Ok(line) = LOGS.try_receive() {
            write_line(class, line.as_bytes()).await?;
        }
        let dropped = LOGS_DROPPED.swap(0, Ordering::Relaxed);
        if dropped != 0 {
            let mut notice = Line::new();
            let _ = write!(
                &mut notice,
                "[  logger] {dropped} line(s) dropped, queue full"
            );
            write_line(class, notice.as_bytes()).await?;
        }

        if class.line_coding().data_rate() == TOUCH_BAUD {
            write_line(class, b"DFU: entering factory bootloader").await?;
            Timer::after(Duration::from_millis(50)).await;
            enter_factory_dfu();
        }

        match select(
            class.read_packet(&mut packet),
            Timer::after(Duration::from_millis(50)),
        )
        .await
        {
            Either::First(Ok(count)) => {
                // Accumulate until a line terminator: an interactive terminal
                // delivers one keystroke per packet, a tool delivers the line
                // at once, and both must work.
                for &byte in &packet[..count] {
                    if byte == b'\r' || byte == b'\n' {
                        if !command.is_empty() {
                            let done = handle_command(class, &command).await?;
                            command.clear();
                            if done {
                                return Ok(());
                            }
                        }
                    } else if command.push(byte).is_err() {
                        command.clear();
                    }
                }
            }
            Either::First(Err(error)) => return Err(error),
            Either::Second(()) => {}
        }
    }
}

/// Returns `Ok(true)` when the session should end (the device is resetting).
async fn handle_command<D: Driver<'static>>(
    class: &mut CdcAcmClass<'static, D>,
    command: &[u8],
) -> Result<bool, EndpointError> {
    let command = trim_ascii(command);
    if command.eq_ignore_ascii_case(b"dfu") {
        write_line(class, b"DFU: entering factory bootloader").await?;
        Timer::after(Duration::from_millis(50)).await;
        enter_factory_dfu();
    } else if command.eq_ignore_ascii_case(b"clear") {
        write_line(class, b"CLEAR: dropping retained failure, resetting").await?;
        Timer::after(Duration::from_millis(50)).await;
        clear_crash();
        // Also mark the boot complete. `clear` used to drop only the panic
        // flag, which meant it could not clear a *hang*: `begin_boot` sets
        // BOOT_IN_PROGRESS on every boot and nothing but `boot_completed`
        // clears it, so a board that hung entered safe mode, stayed in safe
        // mode — where boot never completes by design — and `clear` reset it
        // straight back into safe mode forever. The only escape was a reflash.
        boot_completed();
        cortex_m::peripheral::SCB::sys_reset();
    } else if command.eq_ignore_ascii_case(b"reset") {
        write_line(class, b"RESET: resetting").await?;
        Timer::after(Duration::from_millis(50)).await;
        cortex_m::peripheral::SCB::sys_reset();
    } else if !command.is_empty() {
        write_line(class, b"commands: dfu | clear | reset | help").await?;
    }
    Ok(false)
}

async fn write_line<D: Driver<'static>>(
    class: &mut CdcAcmClass<'static, D>,
    bytes: &[u8],
) -> Result<(), EndpointError> {
    write_bytes(class, bytes).await?;
    write_bytes(class, b"\r\n").await
}

async fn write_bytes<D: Driver<'static>>(
    class: &mut CdcAcmClass<'static, D>,
    bytes: &[u8],
) -> Result<(), EndpointError> {
    // 63-byte chunks keep every write short of the 64-byte endpoint, so no
    // transfer ever needs a zero-length packet to terminate it.
    for chunk in bytes.chunks(63) {
        class.write_packet(chunk).await?;
    }
    Ok(())
}

fn trim_ascii(mut bytes: &[u8]) -> &[u8] {
    while bytes.first().is_some_and(u8::is_ascii_whitespace) {
        bytes = &bytes[1..];
    }
    while bytes.last().is_some_and(u8::is_ascii_whitespace) {
        bytes = &bytes[..bytes.len() - 1];
    }
    bytes
}

/// Reset into the factory bootloader's DFU mode.
fn enter_factory_dfu() -> ! {
    // A retained panic must not survive into the next image: it would put a
    // freshly flashed, working firmware straight into safe mode.
    clear_crash();
    // Nor should the in-progress marker, which would read as a hang. Note this
    // also disarms the reset trap, so re-arm it afterwards.
    // SAFETY: called from `main`'s boot sequence or the console task.
    unsafe {
        (*record()).boot_state = BOOT_COMPLETE;
    }
    compiler_fence(Ordering::SeqCst);

    arm_bootloader_on_reset();
    cortex_m::peripheral::SCB::sys_reset()
}
