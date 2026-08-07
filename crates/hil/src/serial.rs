//! Host side of the firmware's USB CDC diagnostics console.
//!
//! The nRF52840 has no USB Serial/JTAG peripheral, so the board only speaks over
//! USB when the *application* is running and healthy enough to enumerate. That
//! makes port identity load-bearing: the console and the factory bootloader are
//! two different devices that both appear as a COM port, they can swap numbers
//! between resets, and telling them apart by number is how a flashing script
//! ends up uploading into the wrong one.
//!
//! Everything here identifies ports by USB VID/PID, not by name.

use std::{
    collections::BTreeSet,
    io::{self, Read},
    time::{Duration, Instant},
};

use serialport::{SerialPortType, UsbPortInfo};

/// pid.codes in-development allocation, matching `usb_diag::start`.
pub const CONSOLE_VID: u16 = 0x1209;
pub const CONSOLE_PID: u16 = 0x0001;

/// Baud rate that means "reset into the bootloader", not "talk at 1200 baud".
pub const TOUCH_BAUD: u32 = 1200;

/// A serial port with enough USB identity to say what it is.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Port {
    pub name: String,
    pub vid: u16,
    pub pid: u16,
    pub product: Option<String>,
}

impl Port {
    fn from_info(name: String, usb: &UsbPortInfo) -> Self {
        Self {
            name,
            vid: usb.vid,
            pid: usb.pid,
            product: usb.product.clone(),
        }
    }

    /// True when this is the firmware's diagnostics console.
    pub fn is_console(&self) -> bool {
        self.vid == CONSOLE_VID && self.pid == CONSOLE_PID
    }
}

/// Every USB serial port currently present.
pub fn usb_ports() -> io::Result<Vec<Port>> {
    let ports = serialport::available_ports().map_err(io::Error::other)?;
    Ok(ports
        .into_iter()
        .filter_map(|port| match &port.port_type {
            SerialPortType::UsbPort(usb) => Some(Port::from_info(port.port_name.clone(), usb)),
            _ => None,
        })
        .collect())
}

/// Port names currently present, for spotting one that appears later.
pub fn port_names() -> BTreeSet<String> {
    serialport::available_ports()
        .map(|ports| ports.into_iter().map(|port| port.port_name).collect())
        .unwrap_or_default()
}

/// The firmware's diagnostics console, if the application is running.
pub fn find_console() -> io::Result<Option<Port>> {
    Ok(usb_ports()?.into_iter().find(Port::is_console))
}

/// Wait for the console to appear, e.g. after a reset or a flash.
pub fn wait_for_console(timeout: Duration) -> io::Result<Option<Port>> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(port) = find_console()? {
            // Windows lists the port a moment before it will accept an open.
            std::thread::sleep(Duration::from_millis(300));
            return Ok(Some(port));
        }
        if Instant::now() >= deadline {
            return Ok(None);
        }
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// Wait for a port that was not in `before` to appear, and return its name.
///
/// This is how the factory bootloader is found: it enumerates as a *different*
/// device from the application, often on a different COM number, and matching
/// "whatever is new" avoids hardcoding either.
pub fn wait_for_new_port(before: &BTreeSet<String>, timeout: Duration) -> Option<String> {
    let deadline = Instant::now() + timeout;
    loop {
        let now = port_names();
        if let Some(name) = now.difference(before).next() {
            let name = name.clone();
            std::thread::sleep(Duration::from_millis(500));
            return Some(name);
        }
        if Instant::now() >= deadline {
            return None;
        }
        std::thread::sleep(Duration::from_millis(200));
    }
}

/// Ask a running application to reset into the factory bootloader.
///
/// Opening the port at 1200 baud is the Arduino convention, and the firmware
/// watches its CDC line coding for exactly that. DTR is raised and dropped as
/// well, because that is the other half of the convention and costs nothing.
///
/// The port disappearing mid-call is success, not failure — the board reset.
pub fn touch_into_bootloader(port_name: &str) -> io::Result<()> {
    let opened = serialport::new(port_name, TOUCH_BAUD)
        .timeout(Duration::from_millis(200))
        .open();
    match opened {
        Ok(mut port) => {
            let _ = port.write_data_terminal_ready(true);
            std::thread::sleep(Duration::from_millis(60));
            let _ = port.write_data_terminal_ready(false);
            std::thread::sleep(Duration::from_millis(60));
            drop(port);
            Ok(())
        }
        Err(error) => Err(io::Error::other(error)),
    }
}

/// Stream console lines to a callback until `deadline`, or until it returns
/// `false`.
///
/// Returns whether the port stayed open the whole time. A board that resets
/// while being watched takes its port with it; that is a normal end to a
/// session, not an error, and the caller usually wants to reopen.
pub fn stream_lines(
    port_name: &str,
    deadline: Option<Instant>,
    mut on_line: impl FnMut(&str) -> bool,
) -> io::Result<bool> {
    let mut port = serialport::new(port_name, 115_200)
        .timeout(Duration::from_millis(100))
        .open()
        .map_err(io::Error::other)?;
    // Raising DTR is what the firmware waits for before opening a session.
    let _ = port.write_data_terminal_ready(true);

    let mut buffer = [0u8; 512];
    let mut line = Vec::new();
    loop {
        if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
            return Ok(true);
        }
        match port.read(&mut buffer) {
            Ok(0) => {}
            Ok(count) => {
                for &byte in &buffer[..count] {
                    if byte == b'\n' {
                        let text = String::from_utf8_lossy(&line).trim_end().to_string();
                        line.clear();
                        if !text.is_empty() && !on_line(&text) {
                            return Ok(true);
                        }
                    } else if byte != b'\r' {
                        line.push(byte);
                    }
                }
            }
            Err(error) if error.kind() == io::ErrorKind::TimedOut => {}
            // The device went away: it reset, or was unplugged.
            Err(_) => return Ok(false),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn port(vid: u16, pid: u16) -> Port {
        Port {
            name: "COM9".into(),
            vid,
            pid,
            product: None,
        }
    }

    #[test]
    fn only_our_vid_pid_counts_as_the_console() {
        assert!(port(CONSOLE_VID, CONSOLE_PID).is_console());
        // The factory Seeed/Adafruit bootloader also enumerates as a COM port,
        // and uploading the application into it is exactly the mistake that
        // identifying ports by number invites.
        assert!(!port(0x2886, 0x0045).is_console());
        assert!(!port(CONSOLE_VID, 0x0002).is_console());
    }

    #[test]
    fn a_new_port_is_the_one_absent_before() {
        let before: BTreeSet<String> = ["COM3".into(), "COM6".into()].into_iter().collect();
        let after: BTreeSet<String> = ["COM3".into(), "COM5".into(), "COM6".into()]
            .into_iter()
            .collect();
        assert_eq!(
            after.difference(&before).next().map(String::as_str),
            Some("COM5")
        );
    }
}
