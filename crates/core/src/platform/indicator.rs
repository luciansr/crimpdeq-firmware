//! Somewhere to show what the device is doing.

use crate::status::DeviceStatus;

/// The device's status display.
///
/// The port carries a **status, not a colour**. How a status becomes light — an
/// addressable LED on a data pin, the XIAO's built-in RGB, both at once, a
/// magenta test-mode overlay — is entirely the board's business, and putting
/// [`crate::status::Rgb`] in this signature would drag that decision back up
/// into the application.
///
/// `refresh_hz` is the indicator's own preferred update rate rather than a
/// constant the caller picks, because it is a property of the hardware: a
/// breathing animation needs frames often enough not to step, and a WS2812 frame
/// costs a DMA transfer. The board knows both numbers; the application does not.
#[allow(async_fn_in_trait)]
pub trait Indicator {
    /// Show a status. Called once per refresh, so this is also what advances
    /// any animation the implementation keeps.
    async fn show(&mut self, status: DeviceStatus);

    /// Blank the display and leave it blanked.
    async fn off(&mut self);

    /// How often [`Indicator::show`] wants to be called, in hertz.
    fn refresh_hz(&self) -> u32;
}

/// No indicator at all.
///
/// The "or None" case as a type rather than as a `#[cfg]`. A build with no LED
/// wired — or with the `status-led` feature off — uses this, and every
/// conditional-compilation branch that used to guard the LED disappears from the
/// application: the code is written once, against `Indicator`, and the board
/// decides which implementation it gets.
///
/// Zero-sized, and every method is empty, so a build using it optimises the
/// indicator away entirely. It costs the same as the `#[cfg]` did and reads like
/// ordinary code.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NoIndicator;

impl Indicator for NoIndicator {
    async fn show(&mut self, _status: DeviceStatus) {}

    async fn off(&mut self) {}

    /// Slow, but not zero.
    ///
    /// Zero would divide by zero wherever a caller turns this into a period, and
    /// a port whose "nothing to do" value is a landmine in the caller is a bad
    /// port. One hertz costs a wakeup a second in a configuration that has
    /// nothing to display; callers that care can skip the loop entirely.
    fn refresh_hz(&self) -> u32 {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_absent_indicator_costs_nothing() {
        assert_eq!(core::mem::size_of::<NoIndicator>(), 0);
    }

    #[test]
    fn the_absent_indicator_never_reports_a_zero_refresh_rate() {
        // A caller computing a period from this must not divide by zero.
        assert!(NoIndicator.refresh_hz() > 0);
    }

    #[test]
    fn the_absent_indicator_accepts_every_status_without_complaint() {
        pollster::block_on(async {
            let mut indicator = NoIndicator;
            for status in [
                DeviceStatus::Booting,
                DeviceStatus::Advertising,
                DeviceStatus::Connected,
                DeviceStatus::Measuring { load_kg: 42.0 },
                DeviceStatus::LowBattery,
                DeviceStatus::Fault,
            ] {
                indicator.show(status).await;
            }
            indicator.off().await;
        });
    }
}
