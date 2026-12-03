"""Compile the fixture's actual wire formatting and challenge the UART checker."""
import io
from pathlib import Path
import subprocess
import sys

from qualify import Case, Trace, Window, score
from resolution import PERIOD, SWEEP, check_falling_witness, high_ticks, score_steady, score_sweep, score_window
from closure import check_fall_spacing, next_offset, phase_distance


EMITTER = r"""
#include "trace.h"
int main()
{
    char line[128]{};
    const int16_t counts[] = {0, 1, 0};
    const int status[] = {0, 0, 0};
    formatWindow(line, sizeof(line), "probe", 23, 2, 0, 0, 654321U, 654333U, counts, status);
    std::puts(line);
    formatEdge(line, sizeof(line), UINT32_C(4294967280), 1, 1);
    std::puts(line);
    formatEdge(line, sizeof(line), 17, 1, 0);
    std::puts(line);
    std::puts("END");
}
"""


def rejected(operation, description):
    try:
        operation()
    except ValueError:
        return
    raise AssertionError(f"Accepted {description}")


def pulses(widths):
    start = (1 << 32) - PERIOD // 2
    mask = (1 << 32) - 1
    return tuple(edge for i, width in enumerate(widths) for edge in
                 (((start + i * PERIOD) & mask, 1), ((start + i * PERIOD + width) & mask, 0)))


def check_resolution_scoring():
    narrow = pulses([16] * 13)
    assert score_steady(narrow, high_ticks(5, 250))[0] == [16] * 13
    assert score_steady(pulses([3984] * 13), high_ticks(1022, 250))[0] == [3984] * 13
    assert score_steady(pulses([52_000]), high_ticks(1023, 250))[0] == [52_000]
    assert score_steady((), high_ticks(4, 250)) == ([], [])
    for edges, expected, label in (
        (narrow[:10] + narrow[12:], 16, "missing matched edge pair"),
        (pulses([32] * 13), 16, "different fine-duty step"),
        (pulses([PERIOD - 32] * 13), PERIOD - 16, "clipped narrow LOW interval"),
        (narrow, 0, "pulse at zero command"),
        (pulses([3900] * 13), PERIOD, "fragmented full duty"),
    ):
        rejected(lambda: score_steady(edges, expected), label)
    enable = ((narrow[0][0] - 100, 1), (50000, 0))
    window = Window((narrow, (), enable), 100, 750)
    assert check_fall_spacing(window, 0) == PERIOD
    close_falls = Window((pulses([3984, 200]), (), enable), 100, 750)
    rejected(lambda: check_fall_spacing(close_falls, 0), "coast fall too close to the preceding fall")
    assert phase_distance(250, 3970) == 280
    seed = {"offset": 48, "phase_ticks": 3970}
    assert next_offset(0, [seed], []) == 2
    assert next_offset(0, [seed], [{"offset": 2, "phase_ticks": 700}]) == 46
    check_falling_witness(Trace(io.BytesIO(b"FALLS 13 0\n"), io.BytesIO()), window, 0)
    for message in (b"FALLS 12 0\n", b"FALLS 13 -1\n"):
        rejected(lambda: check_falling_witness(Trace(io.BytesIO(message), io.BytesIO()), window, 0),
                 "bad independent falling-edge witness")
    assert score_window(window, 0, 16, has_drive=True)["edge_counts"] == [26, 0, 2]
    zero_bin = Window(((), (), enable), 100, 750)
    assert score_window(zero_bin, 0, 0, has_drive=True)["edge_counts"] == [0, 0, 2]
    rejected(lambda: score_window(zero_bin, 0, 0, has_drive=False), "EN toggles in coast")
    for half_period in (50, 250):
        steps = [high_ticks(count, half_period) for count in SWEEP for _ in range(4)]
        assert score_sweep(pulses(steps), half_period)[0] == steps
        assert score_sweep(pulses([steps[0] // 2, *steps[1:-1], 1]), half_period)[0][-1] == 1
        for boundary in (0, len(steps) - 1):
            malformed = steps.copy()
            malformed[boundary] = PERIOD - 1
            rejected(lambda: score_sweep(pulses(malformed), half_period), "overlong dynamic boundary pulse")
        edges = pulses(steps)
        first_gap = edges[:2] + tuple(((tick + PERIOD) & 0xFFFFFFFF, polarity) for tick, polarity in edges[2:])
        rejected(lambda: score_sweep(first_gap, half_period), "missing initial dynamic cycle")
    rejected(lambda: score_sweep(pulses([2400] * 36), 250), "collapsed dynamic sweep")


def main():
    scratch = Path(sys.argv[1])
    compiler = sys.argv[2]
    source = scratch / "emitter.cpp"
    source.write_text(EMITTER)
    executable = scratch / "emitter"
    subprocess.run([compiler, "-std=c++11", "-Wformat=2", "-Werror=format",
                    "-I", Path(__file__).resolve().parent, source, "-o", executable], check=True)
    raw = subprocess.check_output([executable])
    copied = io.BytesIO()
    window = Trace(io.BytesIO(raw), copied).window("probe", 23)
    assert window == Window(([], [(4294967280, 1), (17, 0)], []), 654321, 654333)
    assert copied.getvalue() == raw
    for altered, description in (
        (raw[:-2], "truncated UART"),
        (raw.replace(b"7280 1 1", b"7280 1 0"), "incorrect edge polarity"),
        (raw.replace(b"654333 0 1 0", b"654333 0 2 0"), "independent count mismatch"),
        (raw.replace(b"23 2 0 0", b"23 2 1 0"), "capture overflow"),
        (raw.replace(b"23 2 0 0", b"23 2 0 1"), "active final output"),
        (raw.replace(b"654333", b"6543\xff3"), "corrupt UART byte"),
    ):
        rejected(lambda: Trace(io.BytesIO(altered), io.BytesIO()).window("probe", 23), description)
    case = Case(0, 15, 0, 0, 0)
    pre = tuple(edge for tick in range(4000, 36000, 4000) for edge in ((tick, 1), (tick + 560, 0)))
    en = ((1000, 1), (33500, 0))
    assert score(case, Window((pre, (), en), 800, 805))["post_enable_rises"] == []
    for bad_edges, description in (
        (((33800, 1), (34360, 0), (37500, 1), (38060, 0)), "two post-EN rises"),
        (((37600, 1), (38160, 0)), "post-EN rise beyond one period"),
    ):
        rejected(lambda: score(case, Window((pre + bad_edges, (), en), 800, 805)), description)
    swapped_latch_order = raw.replace(
        b"EDGE 4294967280 1 1\nEDGE 17 1 0\n", b"EDGE 17 1 0\nEDGE 4294967280 1 1\n")
    assert Trace(io.BytesIO(swapped_latch_order), io.BytesIO()).window(
        "probe", 23, order_latches=True) == window
    check_resolution_scoring()
    print("Production wire formatter and strict UART checker: PASS")


if __name__ == "__main__":
    main()
