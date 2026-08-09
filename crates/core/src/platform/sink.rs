//! Where the application puts things for the radio to notify.

use crate::progressor::Response;

/// The outbound side of the link, as far as the application is concerned.
///
/// Two methods, and **the asymmetry between them is the contract** rather than
/// an implementation detail of whoever wrote the queues:
///
/// - [`PacketSink::send_response`] is `async` and lossless. A response answers a
///   specific command, so a dropped one looks to the client exactly like a
///   command that silently did nothing. Waiting is correct — the caller is not
///   on the acquisition path.
///
/// - [`PacketSink::try_send_measurement`] cannot wait, and says so in its
///   signature by not being `async`. The acquisition loop is paced by the ADC's
///   data-ready signal, so time spent blocking here is time not spent reading
///   conversions — and because reported timestamps come from an output counter
///   rather than from a clock, a stall would emit *contiguous* timestamps across
///   a *discontinuous* signal. The waveform would come back silently
///   time-compressed. Dropping instead leaves a visible gap in the timestamps,
///   which a client can detect; time compression is undetectable.
///
/// Whether that is one queue or two is the board's business. Two is what makes
/// the asymmetry structural rather than a rule someone has to remember: with a
/// separate queue each, the eviction that makes room for a measurement packet
/// cannot reach a pending command response.
///
/// `&self` throughout: three tasks send through the same sink concurrently.
#[allow(async_fn_in_trait)]
pub trait PacketSink {
    /// Queue a command response, waiting for room.
    async fn send_response(&self, response: Response<'_>);

    /// Queue a command response without ever waiting.
    ///
    /// Returns `true` if the response had to be dropped. Separate from
    /// [`PacketSink::send_response`] because the two callers differ in a way that
    /// matters: the measurement loop is free to wait, but the connection loop is
    /// not — waiting there stalls the transport that the queue is drained
    /// *through*, so a full queue would deadlock rather than back-pressure.
    ///
    /// A full control queue means several commands went unanswered, which is
    /// pathological rather than routine; the caller reports it.
    #[must_use = "the return value is `true` when the response was DROPPED, not sent"]
    fn try_send_response(&self, response: Response<'_>) -> bool;

    /// Queue a batch of measurements without ever waiting.
    ///
    /// Returns `true` if a packet had to be discarded to make room. Callers
    /// count that rather than ignoring it: a drop is the only on-device evidence
    /// that the link could not keep up with the configured report rate.
    ///
    /// `#[must_use]` because ignoring it is not hypothetical — `flush_partial`
    /// did, so a run's last packet could be evicted without being counted, and
    /// the end of a run is exactly when the queue is most likely to be full.
    /// The wording is deliberate too: `true` means **dropped**, which is the
    /// opposite of what a bare `if sink.try_send(..)` reads like.
    #[must_use = "the return value is `true` when a packet was DROPPED, not sent"]
    fn try_send_measurement(&self, samples: &[(f32, u32)]) -> bool;

    /// Discard everything queued.
    ///
    /// Called around connect and disconnect: data staged for one client is
    /// meaningless to the next, and a stale command response would arrive
    /// unsolicited.
    fn clear(&self);
}
