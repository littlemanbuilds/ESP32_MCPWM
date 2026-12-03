"""Run finite supplemental trials from a reviewed capture-gap plan."""

import argparse
import hashlib
import io
import json
from pathlib import Path
import re
from time import sleep

from qualify import (CLOCK, KINDS, PERIOD, Case, Trace, preflight, quiet, require,
                     score, ticks_between, verify_bundle)
from resolution import check_falling_witness, high_ticks, score_window, select_resolution, store_row


TICKS_PER_US = CLOCK // 1_000_000
BIN_TICKS = PERIOD // 8
MAX_ATTEMPTS = 12


def phase_distance(target, measured):
    """Return the shortest signed displacement in capture ticks."""
    return (target - measured + PERIOD // 2) % PERIOD - PERIOD // 2


def next_offset(phase_bin, seeds, attempts):
    """Correct the command offset using observed rather than requested phase."""
    target = phase_bin * BIN_TICKS + BIN_TICKS // 2
    anchor = attempts[-1] if attempts else min(seeds, key=lambda row: abs(phase_distance(target, row["phase_ticks"])))
    ideal = (anchor["offset"] + round(phase_distance(target, anchor["phase_ticks"]) / TICKS_PER_US)) % 50
    used = {row["offset"] for row in attempts}
    return min(set(range(50)) - used, key=lambda offset: (abs((offset - ideal + 25) % 50 - 25), offset))


def check_fall_spacing(window, route):
    """Use only actually latched edges to check the separation at the coast boundary."""
    edges = window.channel[route]
    require(len(edges) >= 4, "No measured pair of terminal falling edges")
    separation = ticks_between(edges[-1][0], edges[-3][0])
    require(separation >= 15 * TICKS_PER_US, f"Insufficient measured fall separation: {separation} ticks")
    return separation


def exchange(trace, command, terminal, commands):
    """Keep the original transcript even when a subsequent scorer rejects it."""
    store_row(commands, {"command": command.decode("ascii").rstrip()})
    trace.connection.write(command)
    frames = []
    for _ in range(160):
        line = trace.line()
        if line == terminal:
            return Trace(io.BytesIO(("\n".join(frames) + "\n").encode()), io.BytesIO())
        require(not line.startswith("FAIL"), f"{command!r}: {line}")
        frames.append(line)
    raise ValueError(f"No {terminal} response for {command!r}")


def waveform(trace, target, records, commands):
    number, route, logical = (target[key] for key in ("window", "route", "logical"))
    half = target["half_period"]
    response = exchange(trace, f"closure_wave {number} {route} {logical}\n".encode(), "READY", commands)
    row = {"test": "wave", "target": target}
    try:
        response.expect(f"ROUTE {route} 0 0 0")
        window = response.window("wave", number, order_latches=True)
        check_falling_witness(response, window, route)
        row.update(score_window(window, route, high_ticks(logical, half), has_drive=True))
        row["terminal_fall_separation_ticks"] = check_fall_spacing(window, route)
        require(not response.connection.read(), "Unexpected waveform response data")
        row["status"] = "PASS"
    except ValueError as error:
        row.update(status="FAIL", reason=str(error))
    store_row(records, row)
    return row["status"] == "PASS"


def close_phases(trace, target, identifier, records, commands):
    """Reacquire only missing measured bins and any outstanding HIGH witness."""
    half = target["half_period"]
    need_high = not target["high_seen"]
    valid = True
    targets = sorted(set(target["missing_bins"]) | ({0} if need_high else set()))
    for phase_bin in targets:
        attempts = []
        reached = phase_bin not in target["missing_bins"]
        for _ in range(MAX_ATTEMPTS):
            offset = next_offset(phase_bin, target["seeds"], attempts)
            trial = Case(identifier, target["duty"], KINDS.index(target["operation"]), offset, 0)
            response = exchange(trace, trial.command(), "RECOVER", commands)
            row = {"test": "phase", "half_period": half, "target_bin": phase_bin, "offset": offset,
                   "id": identifier, "duty": trial.duty, "operation": target["operation"]}
            try:
                response.expect("ROUTE 0 0 0 0")
                row.update(score(trial, response.window("shutdown", identifier, order_latches=half == 250), half))
                require(not response.connection.read(), "Unexpected shutdown response data")
            except ValueError as error:
                row.update(status="FAIL", reason=str(error))
            recovery = exchange(trace, b"recover\n", "READY", commands)
            try:
                quiet(recovery.window("recovery", identifier), "supplemental fresh-demand recovery")
                elapsed = re.fullmatch(r"RECOVERY_US (\d+)", recovery.line())
                require(elapsed is not None, "Missing recovery timing")
                row["recovery_us"] = int(elapsed[1])
                require(not recovery.connection.read(), "Unexpected recovery response data")
            except ValueError as error:
                row.update(status="FAIL", reason=str(error))
            identifier += 1
            if row.get("status") == "FAIL":
                store_row(records, row)
                return identifier, False
            row["status"] = "PASS"
            attempts.append(row)
            # Credit only the requested bin. Other observed phases remain in evidence.
            if row["phase_bin"] == phase_bin:
                reached = True
                need_high &= not row["high_at_enable_fall"]
            store_row(records, row)
            if reached and (phase_bin != 0 or not need_high):
                break
        valid &= reached
        if not reached:
            store_row(records, {"test": "phase_gap", "target": target, "missing_bin": phase_bin})
    if need_high:
        store_row(records, {"test": "phase_gap", "target": target, "missing_high_witness": True})
    return identifier, valid and not need_high


def run_mode(port, manifest, profile_plan, half, directory):
    import serial

    directory.mkdir()
    with (directory / "uart.raw").open("xb") as raw, (directory / "results.jsonl").open("x") as records, \
            (directory / "commands.jsonl").open("x") as commands:
        link = serial.Serial(baudrate=115200, timeout=5, write_timeout=1, exclusive=True)
        link.dtr = link.rts = False
        link.port = port
        try:
            link.open()
            link.reset_input_buffer()
            link.rts = True
            sleep(.1)
            link.rts = False
            trace = Trace(link, raw)
            preflight(trace, manifest["elf_sha256"])
            mode = int(half == 250)
            store_row(commands, {"command": f"resolution {mode}"})
            select_resolution(trace, mode, 1 if mode else 5, half)
            valid = True
            for target in profile_plan["waves"]:
                if target["half_period"] == half:
                    valid &= waveform(trace, target, records, commands)
            identifier = 0
            for target in profile_plan["phases"]:
                if target["half_period"] == half:
                    identifier, passed = close_phases(trace, target, identifier, records, commands)
                    valid &= passed
            response = exchange(trace, b"finish\n", "DONE", commands)
            quiet(response.window("final", identifier), "supplemental final idle")
            require(not response.connection.read(), "Unexpected final response data")
            return valid
        except (ValueError, OSError) as error:
            (directory / "failure.txt").write_text(str(error) + "\n")
            return False
        finally:
            if link.is_open:
                link.timeout = .2
                for _ in range(64):
                    tail = link.read(max(1, min(link.in_waiting, 4096)))
                    if not tail:
                        break
                    raw.write(tail)
            link.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("profile", choices=("legacy", "current"))
    parser.add_argument("bundle", type=Path)
    parser.add_argument("plan", type=Path)
    parser.add_argument("plan_sha256")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plan = args.plan.read_bytes()
    require(hashlib.sha256(plan).hexdigest() == args.plan_sha256, "Reviewed plan digest differs")
    manifest = verify_bundle(args.bundle, args.profile)
    profile_plan = json.loads(plan)["profiles"][args.profile]
    args.output.mkdir()
    (args.output / "plan.json").write_bytes(plan)
    (args.output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    results = {str(half): run_mode(args.port, manifest, profile_plan, half, args.output / str(half))
               for half in (50, 250) if any(target["half_period"] == half
                                           for target in profile_plan["waves"] + profile_plan["phases"])}
    (args.output / "summary.json").write_text(json.dumps(results, indent=2) + "\n")
    raise SystemExit(0 if results and all(results.values()) else 1)


if __name__ == "__main__":
    main()
