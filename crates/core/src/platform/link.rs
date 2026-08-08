//! One live connection, as bytes.

/// The inbound half of a connection.
///
/// **Deliberately not a GATT abstraction.** Services, the attribute table, the
/// packet pool and the notification path are where a BLE stack's type
/// parameters live, and dragging those up here would mean the application had
/// opinions about them. What the application actually wants from a connection
/// is narrower than that: the next thing a client asked for, and to be told
/// when the client is gone.
///
/// The outbound half is deliberately absent too. Notifications are drained from
/// the queue behind [`PacketSink`](super::PacketSink) by whoever owns the radio,
/// because a port for that would have to hand every packet across the boundary
/// at up to 45 a second and would buy nothing: there is no policy in it.
#[allow(async_fn_in_trait)]
pub trait Link {
    /// Wait for the next command from the client.
    ///
    /// Copies the payload into `buffer` and returns its length. `None` means the
    /// **link has ended** — that is the only way this reports a disconnect, so a
    /// caller that ignores it will wait forever rather than tear down.
    ///
    /// Copying rather than lending is what makes this a port at all: on at least
    /// one stack the bytes live in a connection packet that is recycled the
    /// moment the event is acknowledged, so a borrow could not outlive the call.
    /// Commands are rare and tiny — ten bytes is the largest the protocol
    /// defines — so the copy costs nothing worth measuring.
    async fn next_command(&self, buffer: &mut [u8]) -> Option<usize>;
}
