#!/usr/bin/env python3
"""Host-side BLE test client for Crimpdeq / Tindeq Progressor firmware.

Connects to the device, drives the Control Point, decodes the Data Point
notification stream, and reports on what actually arrived: observed report rate,
timestamp spacing and jitter, dropped or malformed packets, and — when the
firmware is running its synthetic load cell — whether the generated waveform
survives the acquisition -> resample -> report chain at the right frequency and
amplitude.

Requires `bleak`. `numpy` is optional and only speeds up the spectral check.

    pip install -r requirements.txt
    python crimpdeq_client.py scan
    python crimpdeq_client.py measure --seconds 10
    python crimpdeq_client.py waveform --shape sine --frequency 3 --amplitude 20
    python crimpdeq_client.py matrix
"""

from __future__ import annotations

import argparse
import asyncio
import math
import statistics
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Callable, Iterable, Sequence

try:
    from bleak import BleakClient, BleakScanner
except ImportError:  # pragma: no cover - dependency guidance
    sys.exit("bleak is required: pip install -r requirements.txt")

# ---------------------------------------------------------------------------
# Protocol constants. These mirror `crates/core/src/progressor.rs`; if the
# firmware changes, this is the file that has to change with it.
# ---------------------------------------------------------------------------

SERVICE_UUID = "7e4e1701-1ea6-40c9-9dcc-13d34ffead57"
DATA_POINT_UUID = "7e4e1702-1ea6-40c9-9dcc-13d34ffead57"
CONTROL_POINT_UUID = "7e4e1703-1ea6-40c9-9dcc-13d34ffead57"

# Control Point opcodes.
CMD_TARE = 0x64
CMD_START_MEASUREMENT = 0x65
CMD_STOP_MEASUREMENT = 0x66
CMD_ADD_CALIBRATION_POINT = 0x69
CMD_GET_APP_VERSION = 0x6B
CMD_SHUTDOWN = 0x6E
CMD_SAMPLE_BATTERY = 0x6F
CMD_GET_PROGRESSOR_ID = 0x70
CMD_GET_CALIBRATION = 0x72
CMD_DEFAULT_CALIBRATION = 0x74
CMD_TEST_MODE = 0x7F  # test-mode builds only

# Data Point response codes.
RES_COMMAND = 0x00
RES_WEIGHT = 0x01
RES_RFD_PEAK = 0x02
RES_RFD_PEAK_SERIES = 0x03
RES_LOW_POWER = 0x04
RES_CALIBRATION_FACTOR = 0x05
RES_CALIBRATION_POINT = 0x06
RES_TEST_MODE_CONFIG = 0x7F

# Test-mode sub-commands.
SUB_SET_WAVEFORM = 0x01
SUB_SET_AMPLITUDE = 0x02
SUB_SET_OFFSET = 0x03
SUB_SET_FREQUENCY = 0x04
SUB_SET_CHIRP_END = 0x05
SUB_SET_PERIOD = 0x06
SUB_SET_NOISE = 0x07
SUB_RESTART = 0x08
SUB_QUERY_CONFIG = 0x09

WAVEFORMS = {
    "constant": 0,
    "sine": 1,
    "ramp": 2,
    "step": 3,
    "chirp": 4,
    "hangboard": 5,
    "table": 6,
    "critical-force": 7,
}
WAVEFORM_NAMES = {value: name for name, value in WAVEFORMS.items()}

SAMPLE_SIZE = 8  # f32 weight + u32 microsecond timestamp
DEFAULT_NAME_PREFIX = "Progressor"


# ---------------------------------------------------------------------------
# Decoding
# ---------------------------------------------------------------------------


@dataclass
class Sample:
    """One reported measurement."""

    weight_kg: float
    timestamp_us: int


@dataclass
class TestModeConfig:
    """The synthetic load cell's configuration, as reported by the device."""

    waveform: str
    amplitude_kg: float
    offset_kg: float
    frequency_hz: float
    noise_kg: float
    adc_rate_hz: int
    report_rate_hz: int
    samples_per_packet: int

    def __str__(self) -> str:
        return (
            f"{self.waveform} amplitude={self.amplitude_kg:g}kg "
            f"offset={self.offset_kg:g}kg frequency={self.frequency_hz:g}Hz "
            f"noise={self.noise_kg:g}kg | ADC {self.adc_rate_hz}Hz -> "
            f"report {self.report_rate_hz}Hz, {self.samples_per_packet}/packet"
        )


@dataclass
class Capture:
    """Everything observed during one measurement run."""

    samples: list[Sample] = field(default_factory=list)
    packet_sizes: list[int] = field(default_factory=list)
    packet_arrival_s: list[float] = field(default_factory=list)
    malformed: list[str] = field(default_factory=list)
    other_responses: list[tuple[int, bytes]] = field(default_factory=list)
    started_at: float = 0.0
    stopped_at: float = 0.0

    @property
    def wall_seconds(self) -> float:
        return max(self.stopped_at - self.started_at, 1e-9)


def decode_notification(payload: bytes, capture: Capture) -> None:
    """Decode one Data Point notification into `capture`."""
    now = time.perf_counter()
    if len(payload) < 2:
        capture.malformed.append(f"short notification ({len(payload)} bytes)")
        return

    code, length = payload[0], payload[1]
    body = payload[2:]
    if len(body) != length:
        capture.malformed.append(
            f"code {code:#04x}: declared {length} bytes, got {len(body)}"
        )
        return

    if code == RES_WEIGHT:
        if length % SAMPLE_SIZE:
            capture.malformed.append(
                f"weight payload {length} is not a multiple of {SAMPLE_SIZE}"
            )
            return
        count = length // SAMPLE_SIZE
        for index in range(count):
            offset = index * SAMPLE_SIZE
            weight, timestamp = struct.unpack_from("<fI", body, offset)
            capture.samples.append(Sample(weight, timestamp))
        capture.packet_sizes.append(count)
        capture.packet_arrival_s.append(now)
    else:
        capture.other_responses.append((code, bytes(body)))


def decode_test_mode_config(body: bytes) -> TestModeConfig | None:
    """Decode a 0x7F test-mode configuration report."""
    expected = 1 + 4 * 4 + 2 * 4 + 1
    if len(body) < expected:
        return None
    waveform = body[0]
    amplitude, offset, frequency, noise = struct.unpack_from("<ffff", body, 1)
    adc_rate, report_rate = struct.unpack_from("<II", body, 17)
    return TestModeConfig(
        waveform=WAVEFORM_NAMES.get(waveform, f"unknown({waveform})"),
        amplitude_kg=amplitude,
        offset_kg=offset,
        frequency_hz=frequency,
        noise_kg=noise,
        adc_rate_hz=adc_rate,
        report_rate_hz=report_rate,
        samples_per_packet=body[25],
    )


# ---------------------------------------------------------------------------
# Analysis
# ---------------------------------------------------------------------------


@dataclass
class Analysis:
    """Verdict on a capture."""

    sample_count: int
    packet_count: int
    observed_rate_hz: float
    packets_per_second: float
    mean_spacing_us: float
    spacing_stdev_us: float
    max_spacing_us: int
    min_spacing_us: int
    jitter_us: float
    non_monotonic: int
    duplicates: int
    gaps: int
    malformed: int
    load_min_kg: float
    load_max_kg: float
    load_mean_kg: float

    def format_lines(self, expected_rate: float | None = None) -> list[str]:
        lines = [
            f"samples              {self.sample_count}",
            f"packets              {self.packet_count} "
            f"({self.packets_per_second:.1f}/s, "
            f"{self.sample_count / max(self.packet_count, 1):.1f} samples each)",
            f"observed report rate {self.observed_rate_hz:.2f} Hz"
            + (
                f"  (configured {expected_rate:g} Hz, "
                f"error {100 * (self.observed_rate_hz - expected_rate) / expected_rate:+.2f}%)"
                if expected_rate
                else ""
            ),
            f"timestamp spacing    {self.mean_spacing_us:.1f} us mean, "
            f"{self.min_spacing_us}..{self.max_spacing_us} us range",
            f"timestamp jitter     {self.jitter_us:.2f} us stdev",
            f"monotonicity         {self.non_monotonic} backwards, "
            f"{self.duplicates} duplicate stamps",
            f"gaps (dropped)       {self.gaps}",
            f"malformed packets    {self.malformed}",
            f"load                 {self.load_min_kg:.2f} .. {self.load_max_kg:.2f} kg "
            f"(mean {self.load_mean_kg:.2f})",
        ]
        return lines


def analyse(capture: Capture, expected_rate_hz: float | None) -> Analysis:
    """Turn a capture into rate, spacing and integrity statistics."""
    samples = capture.samples
    if len(samples) < 2:
        return Analysis(
            len(samples), len(capture.packet_sizes), 0.0, 0.0, 0.0, 0.0, 0, 0, 0.0,
            0, 0, 0, len(capture.malformed), 0.0, 0.0, 0.0,
        )

    deltas = [
        samples[i + 1].timestamp_us - samples[i].timestamp_us
        for i in range(len(samples) - 1)
    ]
    positive = [d for d in deltas if d > 0]
    non_monotonic = sum(1 for d in deltas if d < 0)
    duplicates = sum(1 for d in deltas if d == 0)

    # A gap is a step more than 1.5x the nominal period: the signature of a
    # packet the firmware dropped under BLE backpressure.
    nominal = statistics.median(positive) if positive else 0
    gaps = sum(1 for d in positive if nominal and d > 1.5 * nominal)

    span_us = samples[-1].timestamp_us - samples[0].timestamp_us
    observed_rate = (len(samples) - 1) / (span_us / 1e6) if span_us > 0 else 0.0

    # Jitter is measured against the regular steps only; a genuine dropped
    # packet is a gap, not jitter, and lumping them together hides both.
    regular = [d for d in positive if not nominal or d <= 1.5 * nominal]
    weights = [s.weight_kg for s in samples]

    return Analysis(
        sample_count=len(samples),
        packet_count=len(capture.packet_sizes),
        observed_rate_hz=observed_rate,
        packets_per_second=len(capture.packet_sizes) / capture.wall_seconds,
        mean_spacing_us=statistics.fmean(regular) if regular else 0.0,
        spacing_stdev_us=statistics.pstdev(regular) if len(regular) > 1 else 0.0,
        max_spacing_us=max(positive) if positive else 0,
        min_spacing_us=min(positive) if positive else 0,
        jitter_us=statistics.pstdev(regular) if len(regular) > 1 else 0.0,
        non_monotonic=non_monotonic,
        duplicates=duplicates,
        gaps=gaps,
        malformed=len(capture.malformed),
        load_min_kg=min(weights),
        load_max_kg=max(weights),
        load_mean_kg=statistics.fmean(weights),
    )


def correlate_tone(samples: Sequence[Sample], frequency_hz: float) -> float:
    """Amplitude of a tone at `frequency_hz`, by direct correlation.

    A one-bin DFT rather than a full spectrum: we already know which frequency
    we asked the mock to generate, so this answers "did it survive?" without
    needing numpy or a power-of-two length.
    """
    if not samples or frequency_hz <= 0:
        return 0.0
    real = imaginary = 0.0
    for sample in samples:
        angle = 2 * math.pi * frequency_hz * (sample.timestamp_us / 1e6)
        real += sample.weight_kg * math.cos(angle)
        imaginary += sample.weight_kg * math.sin(angle)
    return 2.0 * math.hypot(real, imaginary) / len(samples)


def dominant_frequency(samples: Sequence[Sample], report_rate_hz: float) -> float:
    """Strongest non-DC frequency in the capture, by coarse spectral search."""
    if len(samples) < 8:
        return 0.0
    span_s = (samples[-1].timestamp_us - samples[0].timestamp_us) / 1e6
    if span_s <= 0:
        return 0.0
    # Resolution is 1/span; search up to Nyquist, skipping DC and the first bin
    # (which just carries any residual offset).
    resolution = 1.0 / span_s
    nyquist = report_rate_hz / 2.0
    best_frequency, best_magnitude = 0.0, 0.0
    steps = min(int(nyquist / resolution), 4000)
    for step in range(2, max(steps, 3)):
        frequency = step * resolution
        magnitude = correlate_tone(samples, frequency)
        if magnitude > best_magnitude:
            best_magnitude, best_frequency = magnitude, frequency
    return best_frequency


# ---------------------------------------------------------------------------
# Device
# ---------------------------------------------------------------------------


class Progressor:
    """A connected Crimpdeq / Progressor device."""

    def __init__(self, client: BleakClient) -> None:
        self.client = client
        self.capture = Capture()
        self._config: TestModeConfig | None = None

    async def subscribe(self) -> None:
        def handler(_characteristic, payload: bytearray) -> None:
            decode_notification(bytes(payload), self.capture)
            if self.capture.other_responses:
                code, body = self.capture.other_responses[-1]
                if code == RES_TEST_MODE_CONFIG:
                    parsed = decode_test_mode_config(body)
                    if parsed:
                        self._config = parsed

        await self.client.start_notify(DATA_POINT_UUID, handler)

    async def write(self, payload: bytes, response: bool = True) -> None:
        await self.client.write_gatt_char(CONTROL_POINT_UUID, payload, response=response)

    async def command(self, opcode: int) -> None:
        await self.write(bytes([opcode]))

    async def tare(self) -> None:
        await self.command(CMD_TARE)

    async def start(self) -> None:
        await self.command(CMD_START_MEASUREMENT)

    async def stop(self) -> None:
        await self.command(CMD_STOP_MEASUREMENT)

    async def battery_mv(self, timeout: float = 2.0) -> int | None:
        return await self._request(CMD_SAMPLE_BATTERY, RES_COMMAND, 4, timeout,
                                   lambda body: struct.unpack("<I", body[:4])[0])

    async def app_version(self, timeout: float = 2.0) -> str | None:
        return await self._request(CMD_GET_APP_VERSION, RES_COMMAND, 1, timeout,
                                   lambda body: body.decode("utf-8", "replace"))

    async def progressor_id(self, timeout: float = 2.0) -> str | None:
        return await self._request(CMD_GET_PROGRESSOR_ID, RES_COMMAND, 6, timeout,
                                   lambda body: body.hex())

    async def calibration_factor(self, timeout: float = 2.0) -> float | None:
        return await self._request(CMD_GET_CALIBRATION, RES_CALIBRATION_FACTOR, 4,
                                   timeout, lambda body: struct.unpack("<f", body[:4])[0])

    async def _request(
        self,
        opcode: int,
        expect_code: int,
        min_length: int,
        timeout: float,
        decode: Callable[[bytes], object],
    ):
        seen = len(self.capture.other_responses)
        await self.command(opcode)
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            for code, body in self.capture.other_responses[seen:]:
                if code == expect_code and len(body) >= min_length:
                    return decode(body)
            await asyncio.sleep(0.02)
        return None

    # --- test mode -------------------------------------------------------

    async def set_waveform(self, name: str) -> None:
        if name not in WAVEFORMS:
            raise ValueError(f"unknown waveform {name!r}; pick from {sorted(WAVEFORMS)}")
        await self.write(bytes([CMD_TEST_MODE, SUB_SET_WAVEFORM, WAVEFORMS[name]]))

    async def set_parameter(self, sub: int, value: float) -> None:
        await self.write(bytes([CMD_TEST_MODE, sub]) + struct.pack("<f", value))

    async def restart_waveform(self) -> None:
        await self.write(bytes([CMD_TEST_MODE, SUB_RESTART]))

    async def query_test_config(self, timeout: float = 2.0) -> TestModeConfig | None:
        self._config = None
        await self.write(bytes([CMD_TEST_MODE, SUB_QUERY_CONFIG]))
        deadline = time.perf_counter() + timeout
        while time.perf_counter() < deadline:
            if self._config:
                return self._config
            await asyncio.sleep(0.02)
        return None

    # --- capture ---------------------------------------------------------

    async def record(self, seconds: float, settle: float = 0.3) -> Capture:
        """Run a measurement for `seconds` and return what arrived."""
        self.capture = Capture()
        await self.start()
        # Discard the first moments: the initial packets can arrive while the
        # connection parameters are still being negotiated.
        await asyncio.sleep(settle)
        self.capture = Capture()
        self.capture.started_at = time.perf_counter()
        await asyncio.sleep(seconds)
        self.capture.stopped_at = time.perf_counter()
        await self.stop()
        await asyncio.sleep(0.15)
        return self.capture


async def find_device(name_prefix: str, address: str | None, timeout: float):
    """Locate a device by address, or by advertised name prefix."""
    if address:
        device = await BleakScanner.find_device_by_address(address, timeout=timeout)
        if not device:
            raise SystemExit(f"No device at address {address}")
        return device

    devices = await BleakScanner.discover(timeout=timeout)
    matches = [d for d in devices if (d.name or "").startswith(name_prefix)]
    if not matches:
        names = ", ".join(sorted({d.name for d in devices if d.name})) or "(none)"
        raise SystemExit(
            f"No device advertising a name starting with {name_prefix!r}.\n"
            f"Visible devices: {names}"
        )
    if len(matches) > 1:
        print("Multiple matches; using the first:")
        for match in matches:
            print(f"  {match.name}  {match.address}")
    return matches[0]


async def connect(args) -> tuple[BleakClient, Progressor]:
    device = await find_device(args.name, args.address, args.scan_timeout)
    print(f"Connecting to {device.name} ({device.address})")
    client = BleakClient(device)
    await client.connect()
    progressor = Progressor(client)
    await progressor.subscribe()
    return client, progressor


# ---------------------------------------------------------------------------
# Commands
# ---------------------------------------------------------------------------


async def cmd_scan(args) -> int:
    print(f"Scanning {args.scan_timeout:g}s ...")
    devices = await BleakScanner.discover(timeout=args.scan_timeout, return_adv=True)
    found = False
    for device, adv in devices.values():
        name = device.name or "(unnamed)"
        service_match = SERVICE_UUID.lower() in [u.lower() for u in adv.service_uuids]
        if not (name.startswith(args.name) or service_match):
            continue
        found = True
        print(f"  {name:<24} {device.address}  RSSI {adv.rssi} dBm"
              + ("  [Progressor service]" if service_match else ""))
    if not found:
        print("  nothing matching found")
    return 0 if found else 1


async def cmd_info(args) -> int:
    client, device = await connect(args)
    try:
        print(f"  app version        {await device.app_version()}")
        print(f"  progressor id      {await device.progressor_id()}")
        battery = await device.battery_mv()
        print(f"  battery            {battery} mV" if battery else "  battery            (no reply)")
        factor = await device.calibration_factor()
        print(f"  calibration factor {factor}")
        config = await device.query_test_config(timeout=1.0)
        if config:
            print(f"  TEST MODE          {config}")
        else:
            print("  test mode          not enabled (no reply to 0x7F)")
    finally:
        await client.disconnect()
    return 0


async def cmd_measure(args) -> int:
    client, device = await connect(args)
    try:
        config = await device.query_test_config(timeout=1.0)
        if config:
            print(f"Device reports: {config}")
        if args.tare:
            print("Taring ...")
            await device.tare()
            await asyncio.sleep(1.0)

        print(f"Recording {args.seconds:g}s ...")
        capture = await device.record(args.seconds)
        expected = float(args.report_rate or (config.report_rate_hz if config else 0)) or None
        report = analyse(capture, expected)
        print()
        for line in report.format_lines(expected):
            print("  " + line)

        if capture.malformed:
            print("\n  malformed detail:")
            for problem in capture.malformed[:10]:
                print(f"    {problem}")

        if args.frequency:
            observed = dominant_frequency(capture.samples, expected or 80.0)
            amplitude = correlate_tone(capture.samples, args.frequency)
            error = abs(observed - args.frequency) / args.frequency * 100
            print()
            print(f"  expected tone        {args.frequency:g} Hz")
            print(f"  dominant frequency   {observed:.3f} Hz ({error:.1f}% off)")
            print(f"  amplitude at tone    {amplitude:.3f} kg")
        if args.csv:
            with open(args.csv, "w", encoding="utf-8") as handle:
                handle.write("timestamp_us,weight_kg\n")
                for sample in capture.samples:
                    handle.write(f"{sample.timestamp_us},{sample.weight_kg:.6f}\n")
            print(f"\n  wrote {len(capture.samples)} samples to {args.csv}")
    finally:
        await client.disconnect()
    return 0


async def cmd_waveform(args) -> int:
    client, device = await connect(args)
    try:
        if await device.query_test_config(timeout=1.0) is None:
            print("Device did not answer 0x7F — this is not a test-mode build.")
            return 2
        if args.shape:
            await device.set_waveform(args.shape)
        if args.amplitude is not None:
            await device.set_parameter(SUB_SET_AMPLITUDE, args.amplitude)
        if args.offset is not None:
            await device.set_parameter(SUB_SET_OFFSET, args.offset)
        if args.frequency is not None:
            await device.set_parameter(SUB_SET_FREQUENCY, args.frequency)
        if args.chirp_end is not None:
            await device.set_parameter(SUB_SET_CHIRP_END, args.chirp_end)
        if args.period is not None:
            await device.set_parameter(SUB_SET_PERIOD, args.period)
        if args.noise is not None:
            await device.set_parameter(SUB_SET_NOISE, args.noise)
        await device.restart_waveform()
        await asyncio.sleep(0.2)
        config = await device.query_test_config()
        print(f"Now generating: {config}")
    finally:
        await client.disconnect()
    return 0


async def cmd_matrix(args) -> int:
    """Sweep waveforms against the currently-flashed rate pair.

    The ADC and report rates are compile-time features, so one flashed build is
    one row of the matrix. This walks every waveform at that build's rates and
    prints a markdown row you can paste into a results table; reflash with the
    next `mock-rate-*` / `report-rate-*` pair and run it again.
    """
    client, device = await connect(args)
    try:
        config = await device.query_test_config(timeout=1.5)
        if config is None:
            print("Device did not answer 0x7F — this is not a test-mode build.")
            return 2
        print(f"Build under test: ADC {config.adc_rate_hz} Hz -> "
              f"report {config.report_rate_hz} Hz "
              f"(ratio {config.adc_rate_hz / config.report_rate_hz:g}), "
              f"{config.samples_per_packet} samples/packet\n")

        header = ("| waveform | samples | rate Hz | err % | spacing us | jitter us "
                  "| gaps | dup | bad | load kg |")
        print(header)
        print("|" + "|".join(["---"] * (header.count("|") - 1)) + "|")

        for shape in args.shapes:
            await device.set_waveform(shape)
            if shape in ("sine", "chirp"):
                await device.set_parameter(SUB_SET_FREQUENCY, args.frequency)
                await device.set_parameter(SUB_SET_AMPLITUDE, args.amplitude)
                await device.set_parameter(SUB_SET_OFFSET, 0.0)
            await device.restart_waveform()
            capture = await device.record(args.seconds)
            report = analyse(capture, config.report_rate_hz)
            error = (
                100 * (report.observed_rate_hz - config.report_rate_hz)
                / config.report_rate_hz
            )
            print(
                f"| {shape} | {report.sample_count} | {report.observed_rate_hz:.2f} "
                f"| {error:+.2f} | {report.mean_spacing_us:.0f} "
                f"| {report.jitter_us:.2f} | {report.gaps} | {report.duplicates} "
                f"| {report.malformed} "
                f"| {report.load_min_kg:.1f}..{report.load_max_kg:.1f} |"
            )

            if shape == "sine":
                observed = dominant_frequency(capture.samples, config.report_rate_hz)
                amplitude = correlate_tone(capture.samples, args.frequency)
                print(
                    f"|   -> tone check | | {observed:.3f} Hz vs {args.frequency:g} Hz "
                    f"| | | | | | | amplitude {amplitude:.2f} kg |"
                )
    finally:
        await client.disconnect()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--name", default=DEFAULT_NAME_PREFIX,
                        help="advertised name prefix to match (default: %(default)s)")
    parser.add_argument("--address", help="connect to this BLE address instead of scanning")
    parser.add_argument("--scan-timeout", type=float, default=6.0,
                        help="seconds to scan for (default: %(default)s)")
    sub = parser.add_subparsers(dest="command", required=True)

    scan = sub.add_parser("scan", help="list matching devices")
    scan.set_defaults(func=cmd_scan)

    info = sub.add_parser("info", help="read version, id, battery, calibration")
    info.set_defaults(func=cmd_info)

    measure = sub.add_parser("measure", help="record and analyse a measurement run")
    measure.add_argument("--seconds", type=float, default=10.0)
    measure.add_argument("--tare", action="store_true", help="tare before recording")
    measure.add_argument("--report-rate", type=float,
                         help="expected report rate, if the device cannot report it")
    measure.add_argument("--frequency", type=float,
                         help="check that a tone at this frequency survived")
    measure.add_argument("--csv", help="write the decoded samples to this file")
    measure.set_defaults(func=cmd_measure)

    waveform = sub.add_parser("waveform", help="reconfigure the synthetic load cell")
    waveform.add_argument("--shape", choices=sorted(WAVEFORMS))
    waveform.add_argument("--amplitude", type=float)
    waveform.add_argument("--offset", type=float)
    waveform.add_argument("--frequency", type=float)
    waveform.add_argument("--chirp-end", type=float)
    waveform.add_argument("--period", type=float)
    waveform.add_argument("--noise", type=float)
    waveform.set_defaults(func=cmd_waveform)

    matrix = sub.add_parser("matrix", help="sweep waveforms at this build's rates")
    matrix.add_argument("--seconds", type=float, default=8.0)
    matrix.add_argument("--frequency", type=float, default=3.0)
    matrix.add_argument("--amplitude", type=float, default=20.0)
    matrix.add_argument("--shapes", nargs="+",
                        default=["constant", "sine", "chirp", "hangboard", "critical-force"])
    matrix.set_defaults(func=cmd_matrix)

    return parser


def main(argv: Iterable[str] | None = None) -> int:
    args = build_parser().parse_args(list(argv) if argv is not None else None)
    try:
        return asyncio.run(args.func(args))
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
