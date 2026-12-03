"""Model and score the isolated 20 kHz center-aligned PWM campaign."""

import argparse
import csv
from itertools import groupby
import json
from pathlib import Path
from statistics import mean
from time import sleep

from qualify import (CLOCK, PERIOD, Trace, preflight, quiet, require,
                     shutdown_cases, ticks_between, verify_bundle)


LOGICAL_MAX = 1023
WIDTH_TOLERANCE = 6  # 75 ns allowed discrepancy, pending fixture validation.
SWEEP = (605, 609, 613, 617, 617, 612, 608, 612, 617)
STATIC = (0, 1, 4, 5, 9, 20, 21, 41, 100, 256, 511, 605, 609, 613, 617,
          768, 982, 983, 1014, 1015, 1022, 1023)


def high_ticks(count, half_period):
    """Return modeled steady high time in 80 MHz capture ticks."""
    if count == LOGICAL_MAX:
        return PERIOD
    compare = min(count * (half_period + 1) // LOGICAL_MAX, half_period - 1)
    return compare * PERIOD // half_period


def write_model(output):
    summary = {}
    with (output / "transfer.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("half_period", "logical", "requested_percent", "compare",
                         "modeled_percent", "error_pp", "modeled_high_ns"))
        for half_period in (50, 250):
            errors = []
            for count in range(LOGICAL_MAX + 1):
                ticks = high_ticks(count, half_period)
                duty = ticks * 100 / PERIOD
                requested = count * 100 / LOGICAL_MAX
                errors.append(duty - requested)
                compare = half_period + 1 if count == LOGICAL_MAX else ticks * half_period // PERIOD
                writer.writerow((half_period, count, requested, compare, duty,
                                 errors[-1], ticks * 1_000_000_000 / CLOCK))
            summary[half_period] = {
                "steady_step_pp": 100 / half_period,
                "maximum_absolute_error_pp": max(map(abs, errors)),
                "rms_error_pp": mean(error**2 for error in errors)**0.5,
                "modeled_frequency_hz": CLOCK / PERIOD,
                "modeled_sweep_percent": [100 * high_ticks(count, half_period) / PERIOD for count in SWEEP],
            }
    return summary


def waveform_edges(edges):
    widths = [ticks_between(edges[i + 1][0], edges[i][0]) for i in range(0, len(edges), 2)]
    periods = [ticks_between(edges[i + 2][0], edges[i][0]) for i in range(0, len(edges) - 2, 2)]
    return widths, periods


def score_steady(edges, expected):
    widths, periods = waveform_edges(edges)
    if expected == 0:
        require(not widths, f"Unexpected zero-bin pulse {widths}")
        return widths, periods
    if expected == PERIOD:
        require(len(widths) == 1 and 550 * 80 <= widths[0] <= 750 * 80,
                f"Expected a single sustained HIGH for full demand, got {widths}")
        return widths, periods
    # Commands start and end at arbitrary phases. Ignore only the explicitly
    # bounded first and last widths. Every intervening period must be present.
    require(len(widths) >= 12 and len(widths) <= 16, f"Incomplete steady capture {widths}")
    require(all(abs(width - expected) <= WIDTH_TOLERANCE for width in widths[1:-1]),
            f"Unexpected pulse widths around {expected} ticks: {widths}")
    require(all(0 < edge <= expected + WIDTH_TOLERANCE for edge in (widths[0], widths[-1])),
            f"Invalid boundary pulse {widths}")
    require(all(abs(period - PERIOD) <= 8 for period in periods[1:]),
            f"Carrier gap or error {periods}")
    require(PERIOD - expected // 2 - 8 <= periods[0] <= PERIOD + 8,
            f"Unexpected first partial cycle {periods[0]}")
    return widths, periods


def score_sweep(edges, half_period):
    widths, periods = waveform_edges(edges)
    expected = [high_ticks(count, half_period) for count in SWEEP]
    require(33 <= len(widths) <= 46, f"Incomplete dynamic capture {len(widths)}")
    phase_shift = max(expected) - min(expected) + 8
    require(all(abs(period - PERIOD) <= phase_shift for period in periods[1:]),
            f"Dynamic capture has carrier gaps {periods}")
    require(all(min(expected) - WIDTH_TOLERANCE <= width <= max(expected) + WIDTH_TOLERANCE
                for width in widths[1:-1]), f"Dynamic width outside expected range {widths}")
    # Enabling and withdrawal can truncate a pulse. A startup rise can also
    # begin at zero, up to half a HIGH interval early relative to the next rise.
    require(0 < widths[0] <= expected[0] + WIDTH_TOLERANCE and
            0 < widths[-1] <= expected[-1] + WIDTH_TOLERANCE,
            f"Dynamic boundary pulse outside expected range {widths}")
    require(PERIOD - expected[0] // 2 - phase_shift <= periods[0] <= PERIOD + phase_shift,
            f"Dynamic first cycle outside startup range {periods[0]}")
    # At zero the compare can change between the two halves of one pulse.
    # Verify a settled run for every plateau and allow those mixed boundary widths.
    cursor = 1
    for level, plateau in groupby(expected):
        needed = 2 * len(tuple(plateau))
        while cursor + needed < len(widths):
            if all(abs(width - level) <= WIDTH_TOLERANCE for width in widths[cursor:cursor + needed]):
                cursor += needed
                break
            cursor += 1
        else:
            raise ValueError(f"No settled run at {level} ticks in {widths}")
    return widths, periods


def score_window(window, route, expected, *, has_drive, sweep_half_period=None):
    elapsed = (window.returned_us - window.request_us) & 0xFFFFFFFF
    bounds = (620, 850) if sweep_half_period is None else (1700, 2300)
    require(bounds[0] <= elapsed <= bounds[1], f"Capture window duration {elapsed} us")
    require(not window.channel[1 - route], "Inactive PWM route recorded edges")
    enable = window.channel[2]
    require(len(enable) == (2 if has_drive else 0), "Unexpected EN edge count")
    edges = window.channel[route]
    if edges:
        require(ticks_between(edges[0][0], enable[0][0]) >= 0, "PWM preceded EN")
    widths, periods = (score_steady(edges, expected) if sweep_half_period is None else
                       score_sweep(edges, sweep_half_period))
    return {"high_ticks": widths, "period_ticks": periods, "command_window_us": elapsed,
            "edge_counts": [len(channel) for channel in window.channel]}


def store_row(record, row):
    record.write(json.dumps(row) + "\n")
    record.flush()

def check_falling_witness(trace, window, route):
    fields = trace.line().split()
    require(len(fields) == 3 and fields[0] == "FALLS" and
            int(fields[1]) == len(window.channel[route]) // 2 and int(fields[2]) == 0,
            f"Independent falling-edge witness mismatch {fields}")


def summarize_steady(rows):
    observed = {}
    frequencies = []
    errors = []
    for row in rows:
        count = row["logical"]
        width = row["expected_width"]
        if 0 < width < PERIOD:
            period = mean(row["period_ticks"][1:])
            measured = mean(row["high_ticks"][1:-1])
            frequencies.append(CLOCK / period)
            errors.append(100 * measured / period - 100 * count / LOGICAL_MAX)
            if width not in observed:
                observed[width] = []
            observed[width].append(measured)
        else:
            errors.append(100 * width / PERIOD - 100 * count / LOGICAL_MAX)
    step = min(observed)
    return {
        "accepted_windows": len(rows),
        "minimum_high_ns": min(observed[step]) * 1_000_000_000 / CLOCK,
        "minimum_low_ns": (PERIOD - max(observed[PERIOD - step])) * 1_000_000_000 / CLOCK,
        "measured_adjacent_step_pp": 100 * (mean(observed[step * 2]) - mean(observed[step])) / PERIOD,
        "maximum_sweep_absolute_error_pp": max(map(abs, errors)),
        "rms_sweep_error_pp": mean(error**2 for error in errors)**0.5,
        "frequency_range_hz": [min(frequencies), max(frequencies)],
        "maximum_frequency_error_hz": max(abs(frequency - CLOCK / PERIOD) for frequency in frequencies),
    }


def isolated_lifecycle(trace, route, high):
    trace.connection.write(f"lifecycle {route} {high}\n".encode())
    trace.expect(f"ROUTE {route} 0 0 0")
    for stage in ("stop", "release", "gap", "acquire"):
        if stage == "acquire":
            trace.expect("MOTOR 0 1")
        quiet(trace.window(f"lifecycle_{stage}", route), f"isolated {stage}")
    trace.expect("READY")


def select_resolution(trace, mode, divider, half_period):
    trace.connection.write(f"resolution {mode}\n".encode())
    trace.expect("MOTOR 0 1")
    trace.expect(f"TIMER 16 {divider} {half_period} 20000")
    quiet(trace.window("selected", mode), "selected timer")
    trace.expect("READY")


def run(trace, elf, record):
    preflight(trace, elf)
    for route, high in ((0, 0), (1, 1)):
        isolated_lifecycle(trace, route, high)
    shutdown = {}
    waveform = {}
    for mode, half_period, divider in ((0, 50, 5), (1, 250, 1)):
        steady = []
        select_resolution(trace, mode, divider, half_period)
        for route in (0, 1):
            for number, count in enumerate((*STATIC, None)):
                command = f"sweep {number} {route}" if count is None else f"wave {number} {route} {count}"
                trace.connection.write((command + "\n").encode())
                trace.expect(f"ROUTE {route} 0 0 0")
                window = trace.window("wave", number, order_latches=True)
                check_falling_witness(trace, window, route)
                expected = None if count is None else high_ticks(count, half_period)
                result = score_window(window, route, expected, has_drive=count != 0,
                                      sweep_half_period=half_period if count is None else None)
                trace.expect("READY")
                row = {"test": "wave", "half_period": half_period, "route": route,
                       "logical": count, "expected_width": expected, **result}
                store_row(record, row)
                if count is not None:
                    steady.append(row)
        waveform[half_period] = summarize_steady(steady)
        shutdown[half_period] = shutdown_cases(trace, record, half_period, recovery_timing=True)
    for centered in (0, 1):
        trace.connection.write(f"mixed {centered}\n".encode())
        trace.expect("ROUTE 0 0 0 0")
        quiet(trace.window("mixed_setup", centered), "mixed-timer setup")
        window = trace.window("mixed", centered, order_latches=True)
        require(not window.channel[1], "Unexpected mixed-mode reverse output")
        for route, expected in ((0, high_ticks(609, 250)), (2, 2000)):
            widths, periods = score_steady(window.channel[route], expected)
            store_row(record, {"test": "mixed", "legacy_centered": bool(centered), "route": route,
                               "high_ticks": widths, "period_ticks": periods})
        quiet(trace.window("mixed_release", centered), "mixed-timer resource release")
        trace.expect("READY" if centered == 0 else "DONE")
    return {"capture_clock_hz": CLOCK, "capture_tick_ns": 1_000_000_000 / CLOCK,
            "width_tolerance_ticks": WIDTH_TOLERANCE, "waveform": waveform, "shutdown": shutdown}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    model = sub.add_parser("model")
    model.add_argument("output", type=Path)
    capture = sub.add_parser("capture")
    capture.add_argument("port")
    capture.add_argument("profile", choices=("legacy", "current"))
    capture.add_argument("bundle", type=Path)
    capture.add_argument("output", type=Path)
    targeted = capture.add_mutually_exclusive_group()
    targeted.add_argument("--lifecycle-only", type=int, choices=(0, 1), metavar="ROUTE",
                          help="score only the split legacy lifecycle on this PWM route")
    targeted.add_argument("--repeat-only", action="store_true", help="score only quiet legacy-to-legacy setup")
    args = parser.parse_args()
    args.output.mkdir()
    if args.action == "model":
        summary = write_model(args.output)
    else:
        import serial

        manifest = verify_bundle(args.bundle, args.profile)
        (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        connection = serial.Serial(baudrate=115200, timeout=5, write_timeout=1, exclusive=True)
        connection.dtr = connection.rts = False
        connection.port = args.port
        with (args.output / "uart.raw").open("xb") as raw, (args.output / "results.jsonl").open("x") as record:
            try:
                connection.open()
                connection.rts = True
                sleep(0.1)
                connection.rts = False
                trace = Trace(connection, raw)
                if args.lifecycle_only is None and not args.repeat_only:
                    summary = run(trace, manifest["elf_sha256"], record)
                else:
                    preflight(trace, manifest["elf_sha256"])
                    if args.repeat_only:
                        select_resolution(trace, 0, 5, 50)
                        summary = {"repeated_legacy_setup_quiet": True}
                    else:
                        isolated_lifecycle(trace, args.lifecycle_only, 0)
                        summary = {"lifecycle_route": args.lifecycle_only, "quiet": True}
            except (ValueError, OSError) as failure:
                (args.output / "failure.txt").write_text(str(failure) + "\n")
                # The fixture can still emit later phase windows after the first
                # check fails. Preserve those frames without scoring a partial run.
                connection.timeout = 0.2
                for _ in range(64):
                    tail = connection.read(max(1, min(connection.in_waiting, 4096)))
                    if not tail:
                        break
                    raw.write(tail)
                raise
            finally:
                connection.close()
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
