use std::{
    fs,
    path::{Path, PathBuf},
};

/// The repo root, derived from this crate's manifest directory.
fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .expect("crates/<name> is two levels below the repo root")
        .to_path_buf()
}

/// Every board crate under `crates/boards/`.
///
/// Discovered rather than listed, so a second controller is covered by these
/// tests the moment it exists — which is the point at which the boundary starts
/// mattering for real.
fn board_crates() -> Vec<PathBuf> {
    let boards = repo_root().join("crates/boards");
    let mut found: Vec<PathBuf> = fs::read_dir(&boards)
        .unwrap_or_else(|_| panic!("{} does not exist", boards.display()))
        .flatten()
        .map(|entry| entry.path())
        .filter(|path| path.join("Cargo.toml").is_file())
        .collect();
    found.sort();
    assert!(
        !found.is_empty(),
        "no board crates under {}",
        boards.display()
    );
    found
}

/// Every `.rs` file under `dir`, recursively.
fn rust_sources(dir: &Path) -> Vec<PathBuf> {
    let mut found = Vec::new();
    let Ok(entries) = fs::read_dir(dir) else {
        panic!("{} does not exist — did a crate move?", dir.display());
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            found.extend(rust_sources(&path));
        } else if path.extension().is_some_and(|extension| extension == "rs") {
            found.push(path);
        }
    }
    found.sort();
    found
}

/// Blank out comments and string literals, keeping line numbers intact.
///
/// Replacing rather than removing means a reported line number still matches the
/// file as a human sees it. String literals go too: a `defmt` format string
/// mentioning a peripheral is prose, not a dependency, and the one place that
/// genuinely matters — a log line naming the chip — should not fail this.
fn strip_comments_and_strings(source: &str) -> String {
    #[derive(Clone, Copy, PartialEq)]
    enum Mode {
        Code,
        LineComment,
        BlockComment,
        Str,
        Char,
    }

    let bytes: Vec<char> = source.chars().collect();
    let mut out = String::with_capacity(source.len());
    let mut mode = Mode::Code;
    let mut depth = 0usize;
    let mut index = 0usize;

    while index < bytes.len() {
        let current = bytes[index];
        let next = bytes.get(index + 1).copied();
        // Newlines always survive, whatever the mode, so line numbers hold.
        let keep = |out: &mut String, character: char| {
            out.push(if character == '\n' { '\n' } else { ' ' });
        };

        match mode {
            Mode::Code => match (current, next) {
                ('/', Some('/')) => {
                    mode = Mode::LineComment;
                    out.push_str("  ");
                    index += 2;
                }
                ('/', Some('*')) => {
                    mode = Mode::BlockComment;
                    depth = 1;
                    out.push_str("  ");
                    index += 2;
                }
                ('"', _) => {
                    mode = Mode::Str;
                    out.push(' ');
                    index += 1;
                }
                ('\'', _) => {
                    // A lifetime (`'static`) is not a character literal. Only
                    // treat it as one when it closes within a few characters.
                    let closes = bytes[index + 1..]
                        .iter()
                        .take(4)
                        .position(|character| *character == '\'');
                    if closes.is_some() {
                        mode = Mode::Char;
                        out.push(' ');
                    } else {
                        out.push(current);
                    }
                    index += 1;
                }
                _ => {
                    out.push(current);
                    index += 1;
                }
            },
            Mode::LineComment => {
                if current == '\n' {
                    mode = Mode::Code;
                }
                keep(&mut out, current);
                index += 1;
            }
            Mode::BlockComment => {
                if current == '/' && next == Some('*') {
                    depth += 1;
                    out.push_str("  ");
                    index += 2;
                } else if current == '*' && next == Some('/') {
                    depth -= 1;
                    if depth == 0 {
                        mode = Mode::Code;
                    }
                    out.push_str("  ");
                    index += 2;
                } else {
                    keep(&mut out, current);
                    index += 1;
                }
            }
            Mode::Str | Mode::Char => {
                let terminator = if mode == Mode::Str { '"' } else { '\'' };
                if current == '\\' {
                    out.push_str("  ");
                    index += 2;
                    continue;
                }
                if current == terminator {
                    mode = Mode::Code;
                }
                keep(&mut out, current);
                index += 1;
            }
        }
    }
    out
}

/// A path relative to the repo root, with forward slashes on every platform.
fn relative(path: &Path) -> String {
    path.strip_prefix(repo_root())
        .unwrap_or(path)
        .display()
        .to_string()
        .replace('\\', "/")
}

/// One forbidden name, and why it is forbidden.
struct Forbidden {
    /// The identifier as it would appear in code.
    name: &'static str,
    /// What it means if this shows up.
    why: &'static str,
}

/// Assert that no file under `dir` names anything in `forbidden`.
fn assert_absent(dir: &Path, forbidden: &[Forbidden], guidance: &str) {
    let mut violations = Vec::new();

    for path in rust_sources(dir) {
        let source = fs::read_to_string(&path).expect("read a source file");
        let code = strip_comments_and_strings(&source);
        for (number, line) in code.lines().enumerate() {
            for entry in forbidden {
                if names(line, entry.name) {
                    violations.push(format!(
                        "  {}:{}  names `{}` — {}",
                        relative(&path),
                        number + 1,
                        entry.name,
                        entry.why
                    ));
                }
            }
        }
    }

    assert!(
        violations.is_empty(),
        "the controller/application boundary has moved:\n{}\n\n{guidance}",
        violations.join("\n")
    );
}

/// Whether `line` uses `name` as a whole identifier.
///
/// A substring match would fire on `saadc_reading` for `saadc`, but also miss
/// nothing — so the boundary is on identifier characters rather than on
/// whitespace, and `embassy_nrf::gpio` still matches `embassy_nrf`.
fn names(line: &str, name: &str) -> bool {
    let is_ident = |character: char| character.is_alphanumeric() || character == '_';
    let mut rest = line;
    while let Some(at) = rest.find(name) {
        let before = rest[..at].chars().next_back();
        let after = rest[at + name.len()..].chars().next();
        let bounded_before = before.is_none_or(|character| !is_ident(character));
        let bounded_after = after.is_none_or(|character| !is_ident(character));
        if bounded_before && bounded_after {
            return true;
        }
        rest = &rest[at + name.len()..];
    }
    false
}

#[test]
fn the_binary_names_no_peripheral() {
    // The binary owns panic handlers, task shims and build-time choices. It
    // depends on a board crate, so nothing stops it reaching for a peripheral
    // except this test — which is exactly why the test exists.
    let forbidden = [
        Forbidden {
            name: "embassy_nrf",
            why: "the HAL belongs to the board crate",
        },
        Forbidden {
            name: "trouble_host",
            why: "the BLE stack belongs to the board crate",
        },
        Forbidden {
            name: "nrf_sdc",
            why: "the BLE controller belongs to the board crate",
        },
        Forbidden {
            name: "nrf_mpsl",
            why: "the radio arbiter belongs to the board crate",
        },
        Forbidden {
            name: "saadc",
            why: "an ADC is a peripheral",
        },
        Forbidden {
            name: "Twim",
            why: "an I2C bus is a peripheral",
        },
        Forbidden {
            name: "Spim",
            why: "an SPI bus is a peripheral",
        },
        Forbidden {
            name: "pac",
            why: "register access belongs to the board crate",
        },
    ];

    assert_absent(
        &repo_root().join("crates/firmware/src"),
        &forbidden,
        "Move it into `crates/boards/nrf52840-xiao` and expose it through a port in \
         `crimpdeq_core::platform`, or through `Board::init`'s `Parts`.",
    );
}

#[test]
fn the_binary_names_no_gpio() {
    // Separate from the test above because the failure reads differently: a pin
    // name in the binary means the pin map has been duplicated, which is the
    // specific regression `pins.rs` exists to prevent. It happened once already,
    // with the startup RGB hardcoding P0.26/P0.30/P0.06 next to a `board.rs`
    // that already named them.
    let source_dir = repo_root().join("crates/firmware/src");
    let mut violations = Vec::new();

    for path in rust_sources(&source_dir) {
        let source = fs::read_to_string(&path).expect("read a source file");
        let code = strip_comments_and_strings(&source);
        for (number, line) in code.lines().enumerate() {
            // `P0_26`, `P1_11`: a port letter, a digit, an underscore, digits.
            let looks_like_a_pin = line
                .split(|c: char| !(c.is_alphanumeric() || c == '_'))
                .any(|word| {
                    let bytes = word.as_bytes();
                    bytes.len() >= 4
                        && bytes[0] == b'P'
                        && bytes[1].is_ascii_digit()
                        && bytes[2] == b'_'
                        && bytes[3..].iter().all(u8::is_ascii_digit)
                        && bytes.len() > 3
                });
            if looks_like_a_pin {
                violations.push(format!("  {}:{}", relative(&path), number + 1));
            }
        }
    }

    assert!(
        violations.is_empty(),
        "the binary names a GPIO directly:\n{}\n\nEvery pin belongs in \
         `crates/boards/nrf52840-xiao/src/pins.rs`, which is the single place they are \
         named.",
        violations.join("\n")
    );
}

#[test]
fn no_board_crate_names_a_driver() {
    // A board's job is wiring: "there is a device on I2C at D4/D5, and here is a
    // page to persist its calibration in". I2C, SPI and the HX711's two-wire
    // clocking are *protocols* — any controller can speak them — so the driver
    // that speaks one belongs to the application, and is composed in the binary
    // from the bus the board hands up.
    //
    // This is the assertion that keeps the inversion from reverting, and it is
    // worth having because reverting it is easy and invisible: a board crate
    // already depends on `crimpdeq-core`, so naming `Nau7802` there compiles.
    // It stopped compiling only because nothing does it.
    let forbidden = [
        Forbidden {
            name: "Nau7802",
            why: "a driver is application code; the board exposes the I2C bus",
        },
        Forbidden {
            name: "Ads1220",
            why: "a driver is application code; the board exposes the SPI bus",
        },
        Forbidden {
            name: "Hx711",
            why: "a driver is application code; the board exposes the two GPIOs",
        },
    ];

    for board in board_crates() {
        assert_absent(
            &board.join("src"),
            &forbidden,
            "Expose the bus from `bus.rs` and compose the driver in \
             `crates/firmware/src/sensor.rs`, which is where the sensor features \
             are declared in the first place.",
        );
    }
}

#[test]
fn the_application_names_no_hal() {
    // A HAL here would put an executor back in the middle of the logic, which is
    // the thing this refactor removed. It would also break the host tests, but
    // only eventually and confusingly — this fails immediately and says why.
    let forbidden = [
        Forbidden {
            name: "embassy_time",
            why: "the clock is the `Clock` port; the board supplies it",
        },
        Forbidden {
            name: "embassy_sync",
            why: "queueing is the `PacketSink` port",
        },
        Forbidden {
            name: "embassy_nrf",
            why: "the application is hardware-agnostic",
        },
        Forbidden {
            name: "embassy_executor",
            why: "the loops are plain `async fn`; the binary spawns them",
        },
        // `critical_section` was on this list and has been deliberately taken
        // off. The rule it enforced — "sharing state is the `StateCell` port" —
        // is still right for *state*, and `StateCell` is still how the device
        // state is shared. But the list is supposed to name things that would
        // put hardware back in the middle of the logic, and `critical-section`
        // is not one: it names no peripheral, no chip and no HAL, it is an
        // interface with implementations for nRF, ESP32 and (for these tests)
        // the host, and this crate still compiles and runs on a laptop with it.
        //
        // What needed it was the bit-banged HX711 (`sensor/hx711.rs`): 24 clock
        // pulses with no framing, where an interrupt taken between two of them
        // stretches one and the reading comes back silently wrong rather than
        // absent. The alternative was leaving the only driver with no host
        // coverage stranded in a board crate — a worse trade for a rule that was
        // over-broad in the first place.
        Forbidden {
            name: "defmt",
            why: "the application returns outcomes; the board logs them",
        },
        Forbidden {
            name: "trouble_host",
            why: "a connection is the `Link` port, which is bytes",
        },
    ];

    assert_absent(
        &repo_root().join("crates/core/src"),
        &forbidden,
        "Add a port in `crimpdeq_core::platform` and let the board implement it. \
         The rule that keeps this crate host-testable is that it takes no \
         dependency it cannot run on a laptop.",
    );
}

#[test]
fn the_application_names_no_board() {
    // The HAL guard above catches a board's *dependencies* leaking into the
    // application. This catches a subtler thing: code that takes no hardware
    // dependency at all but is still written for one named controller.
    //
    // `crimpdeq_core::battery` held `xiao_nrf52840_battery_mv` and an ESP32-C3
    // divider — pure integer arithmetic, no HAL, host-tested, and every guard
    // green. They were still board code sitting in the hardware-agnostic crate,
    // and the tell was in the name.
    //
    // The tokens come from the board directory names rather than a list, so a
    // new controller is covered the moment its crate exists — which is also the
    // moment someone is most likely to reach for "just this one constant".
    let tokens: Vec<String> = board_crates()
        .iter()
        .filter_map(|board| board.file_name()?.to_str())
        .flat_map(|name| name.split('-'))
        .map(str::to_lowercase)
        .collect();

    let mut violations = Vec::new();
    for path in rust_sources(&repo_root().join("crates/core/src")) {
        let source = fs::read_to_string(&path).expect("read a source file");
        // Comments and string literals go, as everywhere else here: prose
        // explaining *why* a board is not named — which the module docs in
        // `battery.rs` now do at length — is the opposite of a violation.
        let code = strip_comments_and_strings(&source).to_lowercase();
        for (number, line) in code.lines().enumerate() {
            for token in &tokens {
                // Substring, not whole-identifier: the name that started this
                // was `xiao_nrf52840_battery_mv`, where every token is welded
                // to its neighbours by underscores.
                if line.contains(token.as_str()) {
                    violations.push(format!(
                        "  {}:{}  names the board `{token}`",
                        relative(&path),
                        number + 1,
                    ));
                }
            }
        }
    }

    assert!(
        violations.is_empty(),
        "the application names a specific controller:\n{}\n\nTake the board's \
         numbers as parameters and let the board name them — see \
         `battery_mv_from_counts` and `BoardBattery`'s constants. That keeps \
         the arithmetic host-tested, which moving it into a `no_std` board \
         crate would not.",
        violations.join("\n"),
    );
}

#[test]
fn the_application_declares_no_hardware_dependency() {
    // The build-graph half. Cargo already makes this impossible to violate by
    // accident — `crimpdeq-core` cannot name a board crate it does not depend on
    // — but asserting it records the intent, and catches someone adding the
    // dependency *before* they add the code that needs it.
    let manifest = fs::read_to_string(repo_root().join("crates/core/Cargo.toml"))
        .expect("read the core manifest");
    let dependencies = manifest
        .split("[dependencies]")
        .nth(1)
        .expect("core has a [dependencies] section");

    // `critical-section` is deliberately absent from this list, for the reason
    // recorded in `the_application_names_no_hal`: it is a portable interface
    // with a host implementation, not a hardware dependency, and this crate
    // still builds and tests on a laptop with it declared.
    //
    // Unlike the source guards, this one does *not* strip comments — a manifest
    // is short enough to read, and a TOML comment naming a crate is close
    // enough to declaring it to be worth flagging. It does mean prose in
    // `core/Cargo.toml` explaining *why* something is absent has to avoid
    // spelling the name, which has caught a comment once already.
    for forbidden in [
        "crimpdeq-board",
        "embassy",
        "trouble-host",
        "defmt",
        "nrf-",
        "cortex-m",
    ] {
        assert!(
            !dependencies.contains(forbidden),
            "`crimpdeq-core` declares a dependency on `{forbidden}`.\n\nThis crate \
             compiles and is unit-tested on the host; a hardware dependency here \
             ends that, and takes ~290 tests with it.",
        );
    }
}

#[test]
fn the_boundary_tests_can_actually_fail() {
    // A check that never fires is indistinguishable from a check that cannot.
    // These two lines are what every assertion above is built on.
    let source = "let x = embassy_nrf::init(); // embassy_nrf in a comment\n";
    let stripped = strip_comments_and_strings(source);
    assert!(names(&stripped, "embassy_nrf"), "code should be seen");
    assert_eq!(
        stripped.matches("embassy_nrf").count(),
        1,
        "the comment's mention should have been stripped: {stripped:?}"
    );

    // Line numbers must survive stripping, or a violation points at the wrong
    // place — which is worse than not reporting one.
    let multi = "// comment\n/* block\n   block */\nlet y = 1;\n";
    assert_eq!(strip_comments_and_strings(multi).lines().count(), 4);

    // A lifetime is not a character literal.
    assert!(names(
        &strip_comments_and_strings("fn f(x: &'static Twim) {}"),
        "Twim"
    ));

    // A substring is not a match.
    assert!(!names("let saadc_reading = 1;", "saadc"));
    assert!(names("use embassy_nrf::saadc::Saadc;", "saadc"));
}

#[test]
fn every_board_crate_implements_the_ports() {
    // The contract a second controller has to meet, stated as a test rather than
    // as prose someone has to find. Adding `crates/boards/esp32c3-xiao` and
    // getting these names wrong should fail here, not three hours into a port.
    for board in board_crates() {
        let source: String = rust_sources(&board.join("src"))
            .iter()
            .map(|path| fs::read_to_string(path).expect("read a board source file"))
            .collect();

        for port in [
            "impl Clock for",
            "impl StateCell for",
            "impl PacketSink for",
            "impl BatterySensor for",
            "impl PowerControl for",
            "impl Link for",
        ] {
            assert!(
                source.contains(port),
                "`{}` has no `{port} …` — every board must implement every port \
                 in `crimpdeq_core::platform`, or the application cannot run on it.",
                relative(&board),
            );
        }

        // `Board::init` is the one thing that is not a port, because startup is
        // genuinely irregular per controller. It still has to exist.
        assert!(
            source.contains("pub async fn init("),
            "`{}` has no `Board::init` — the binary calls it to get its `Parts`.",
            relative(&board),
        );
    }
}

#[test]
fn no_board_crate_reaches_up_into_the_binary() {
    // Boards sit below the application and below the binary. A board naming the
    // binary would be a dependency cycle cargo would reject, but a board naming
    // *another board* would not — and that is how two controllers quietly become
    // one controller with a flag.
    let boards = board_crates();
    for board in &boards {
        let manifest = fs::read_to_string(board.join("Cargo.toml")).expect("read a board manifest");
        let dependencies = manifest
            .split("[dependencies]")
            .nth(1)
            .expect("a board crate has dependencies");

        assert!(
            !dependencies.contains("crimpdeq = "),
            "`{}` depends on the binary; the arrow points the other way.",
            relative(board),
        );
        for other in &boards {
            if other == board {
                continue;
            }
            let name = other
                .file_name()
                .and_then(|name| name.to_str())
                .expect("a board directory name");
            assert!(
                !dependencies.contains(name),
                "`{}` depends on the board crate `{name}`. Controllers are \
                 siblings: anything two of them share belongs in `crimpdeq-core`.",
                relative(board),
            );
        }
    }
}
