//! The battery, and the switch that turns the device off.

/// The battery, in millivolts.
///
/// **Millivolts, and the controller does the arithmetic.** This is the whole
/// point of the port: how a board arrives at a voltage differs by far more than
/// a scaling constant. One reads a 12-bit converter against an internal
/// reference through a resistor divider; another uses a different divider ratio
/// and a different converter entirely; a board with an embedded fuel gauge does
/// no ADC arithmetic at all and reads the cell over a bus. Handing raw counts up
/// would make the application responsible for all three, which is how adding a
/// controller turns into an application change.
///
/// Millivolts specifically, rather than a percentage, because that is what the
/// protocol reports: [`Response::SampleBatteryVoltage`] carries millivolts, and
/// a gauge that knows state of charge also knows cell voltage.
///
/// [`Response::SampleBatteryVoltage`]: crate::progressor::Response::SampleBatteryVoltage
#[allow(async_fn_in_trait)]
pub trait BatterySensor {
    /// One usable reading, in millivolts.
    ///
    /// Free to take as long as it needs — the caller polls this on a slow timer,
    /// so an implementation that averages twenty conversions ten milliseconds
    /// apart is entirely reasonable, and is what this board does.
    async fn read_mv(&mut self) -> u32;
}

/// Shutting the device down.
#[allow(async_fn_in_trait)]
pub trait PowerControl {
    /// Commit anything held in RAM that must survive the power going away.
    ///
    /// Separate from [`PowerControl::power_off`] because the application needs a
    /// moment between them: a flush is only useful if the notification it
    /// answers has had time to leave, and the caller is the only thing that
    /// knows that.
    async fn flush_storage(&mut self);

    /// Enter the deepest sleep this board has.
    ///
    /// Expected not to return. It is not typed `-> !` because it sometimes
    /// does: with a debugger attached, Nordic may emulate System OFF and resume.
    /// An implementation must never let normal firmware continue from that
    /// half-shut-down state, and the application does not resume either — it
    /// keeps stepping, sees the same state, and does nothing.
    async fn power_off(&mut self);
}
