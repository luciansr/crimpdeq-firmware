//! Stream the firmware's USB CDC diagnostics console.
//!
//! ```text
//! cargo run -p crimpdeq-hil --bin monitor
//! cargo run -p crimpdeq-hil --bin monitor -- --seconds 20
//! cargo run -p crimpdeq-hil --bin monitor -- --send dfu
//! ```
//!
//! Reconnects across resets by default, which is what makes it usable for
//! watching a boot: the interesting moment is often the reset itself, and a
//! monitor that exits when the port disappears misses everything after it.

use std::{
    io::Write,
    process::ExitCode,
    time::{Duration, Instant},
};

use crimpdeq_hil::serial;

fn main() -> ExitCode {
    let mut seconds: Option<u64> = None;
    let mut send: Option<String> = None;
    let mut once = false;

    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--seconds" | "-s" => seconds = args.next().and_then(|value| value.parse().ok()),
            "--send" => send = args.next(),
            "--once" => once = true,
            "--help" | "-h" => {
                println!(
                    "usage: monitor [--seconds N] [--send COMMAND] [--once]\n\
                     \n\
                     Streams the Crimpdeq USB console. Without --seconds it runs until\n\
                     interrupted, reopening the port whenever the board resets.\n\
                     \n\
                     --send writes one console command (dfu | clear | reset) and keeps\n\
                     streaming the reply."
                );
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::FAILURE;
            }
        }
    }

    let deadline = seconds.map(|seconds| Instant::now() + Duration::from_secs(seconds));

    // A board that is asleep, unplugged or stuck in the bootloader has no
    // console. Say which, rather than just failing to find a port.
    let Some(port) = wait_for_board(deadline) else {
        report_no_console();
        return ExitCode::FAILURE;
    };
    eprintln!("monitor: attached to {} ({})", port.name, describe(&port));

    if let Some(command) = &send {
        if let Err(error) = send_command(&port.name, command) {
            eprintln!("monitor: could not send {command:?}: {error}");
            return ExitCode::FAILURE;
        }
        eprintln!("monitor: sent {command:?}");
    }

    let start = Instant::now();
    loop {
        let name = match serial::find_console() {
            Ok(Some(port)) => port.name,
            _ => match serial::wait_for_console(Duration::from_secs(10)) {
                Ok(Some(port)) => {
                    eprintln!("monitor: reattached to {}", port.name);
                    port.name
                }
                _ => {
                    eprintln!("monitor: console gone");
                    return ExitCode::FAILURE;
                }
            },
        };

        let stayed = serial::stream_lines(&name, deadline, |line| {
            println!("{:8.3} {line}", start.elapsed().as_secs_f64());
            let _ = std::io::stdout().flush();
            true
        });

        match stayed {
            Ok(true) => return ExitCode::SUCCESS,
            // The port vanished: the board reset. That is usually the event
            // being watched, so say so and pick it back up.
            Ok(false) | Err(_) if !once => {
                if deadline.is_some_and(|deadline| Instant::now() >= deadline) {
                    return ExitCode::SUCCESS;
                }
                eprintln!("monitor: board reset, waiting for it to come back");
            }
            _ => return ExitCode::SUCCESS,
        }
    }
}

fn wait_for_board(deadline: Option<Instant>) -> Option<serial::Port> {
    let timeout = deadline
        .map(|deadline| deadline.saturating_duration_since(Instant::now()))
        .unwrap_or(Duration::from_secs(15));
    serial::wait_for_console(timeout).ok().flatten()
}

fn describe(port: &serial::Port) -> String {
    port.product
        .clone()
        .unwrap_or_else(|| format!("{:04x}:{:04x}", port.vid, port.pid))
}

fn send_command(port_name: &str, command: &str) -> std::io::Result<()> {
    let mut port = serialport::new(port_name, 115_200)
        .timeout(Duration::from_millis(500))
        .open()
        .map_err(std::io::Error::other)?;
    port.write_data_terminal_ready(true)
        .map_err(std::io::Error::other)?;
    // The firmware only opens a session once DTR is asserted; a command written
    // before that is read and discarded.
    std::thread::sleep(Duration::from_millis(300));
    port.write_all(command.as_bytes())?;
    port.write_all(b"\r\n")?;
    port.flush()
}

fn report_no_console() {
    eprintln!("monitor: no Crimpdeq console found.");
    let ports = serial::usb_ports().unwrap_or_default();
    if ports.is_empty() {
        eprintln!("  No USB serial ports at all — is the board plugged in?");
    } else {
        eprintln!("  USB serial ports present:");
        for port in ports {
            eprintln!(
                "    {}  {:04x}:{:04x}  {}",
                port.name,
                port.vid,
                port.pid,
                port.product.unwrap_or_default()
            );
        }
        eprintln!(
            "  None of these is the console ({:04x}:{:04x}). If one is the factory\n  \
             bootloader, the board is waiting for an upload: run `--bin flash`.",
            serial::CONSOLE_VID,
            serial::CONSOLE_PID
        );
    }
    eprintln!("  A board in deep sleep answers nothing at all; press reset to bring it back.");
}
