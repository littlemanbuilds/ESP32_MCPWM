# ESP32_MCPWM tests

The test folder separates host-verifiable software behavior from target and physical validation.

## Native suite

Run:

```bash
bash test/run_native_tests.sh
```

The suite builds as C++11 with strict warnings. It uses deterministic Arduino, GPIO, MCPWM and `esp_timer` mocks and covers setup/containment, physical output ordering, custom-driver interface truthfulness, explicit drive/coast/brake behavior, literal changed semantics, lifecycle failures, software faults, MCPWM hardware-fault configuration, dither failure containment, capture, readback and commissioning API gating.

Focused regressions also cover timer/signal mapping, instance ownership/reuse/quarantine, shared hardware-fault unit exclusion, GPIO conflicts, failed recovery admission, concurrent fault assertions and exact legacy deadtime forwarding. Commissioning tests cover stopped/faulted rejection, raw status, failure and return to normal commands.

The same script also runs a synchronized ISR/task concurrency stress case.

The shutdown-aperture regression runs the production backend with a buffered
comparator model. It checks EN and pad routing before compare writes, including
pending demand, both directions, timer phases, stop and software fault coast.
Separate stale-compare timing simulation demonstrates the released failure
condition with an injected write delay. That delay is a model input. On
restoration, the quiet-route witness rejects reconnecting with a nonzero active
compare, and fault or timer-event loss must retain suppression.

The center-aligned transfer test drives all 1,023 positive logical counts in
both directions plus quiet zero output. It verifies the comparator bounds, the
physical step and the error for each resolution, including a synthetic sweep
with small demand reductions. Unsupported target and SDK builds exercise
rejection alongside successful legacy setup.

The isolated target fixture in `hardware/shutdown` adds shared-clock GPIO edge
capture and independent pulse counting. Separate capture registers time rising
and falling edges on the active PWM route. The opposite route keeps an
independent pulse counter, so activity there rejects the trial. Its schedule covers six forward
command/operation pairs across all eight measured phase bins, followed by targeted
reverse-route checks from quiet. It checks at most one rising edge after EN
withdrawal within one 20 kHz period, idle and wiring checks, quiet recovery, and
final inactivity. It is intended for an unloaded ESP32-S3 with USB logic power
and the loopbacks encoded in the fixture.

The v2.2.0 loopback campaign uses a 16 MB ESP32-S3 DevKitC-1 with USB power and
1 kΩ series resistors on GPIO15 → GPIO4, GPIO16 → GPIO6 and GPIO17 → GPIO2.
Confirm the wiring and disconnect any driver, motor and external power before
using the fixture. The mixed-timer trials use GPIO18 as an unloaded PWM output.
The scorer compares latched edges to independent pulse counts and verifies the
carrier and output widths, including narrow HIGH and LOW intervals. Its width
tolerance is 75 ns on an 80 MHz capture clock. The hardware run must establish
actual uncertainty and repeatability before claiming that fidelity.

The split lifecycle stimulus tests STOP, destruction, an unowned interval and
fresh setup in four windows. Repeat it with both PWM capture routes. With a
baseline bundle compiled from the v2.1.2 Git object, pass `--repeat-only`
for a contiguous repeated-setup witness, or `--lifecycle-only 0` or
`--lifecycle-only 1` for the split windows. A failed
quiet window remains a failed trial and later emitted UART is retained for
diagnosis. The host mock tests verify pull and output-enable ordering. The GPIO
loopback establishes only observed digital levels.

Waveform measurements use the fourth PCNT unit to count falling edges on the
selected PWM independently of the capture latches and the per-input rise counts.
Missing or mismatched edges fail the window. With a calibrated independent
timebase, use simultaneous channels on EN and both PWM paths to measure an
absolute carrier or established pulse-width uncertainty. Resolve 200 ns HIGH
and LOW intervals with timing uncertainty small compared with the duty step.

For the focused follow-up, `closure.py` takes the reviewed plan and its
SHA-256, the SDK profile and the exact fixture bundle. It runs only the named
near-full-duty windows and missing shutdown phase bins. In targeted waveform
windows the fixture requests coast well inside the last HIGH interval to
separate the natural falling edge from the coast-induced falling edge.
The scorer still requires complete timestamps and both independent counts.
Shutdown proposals use observed phases to adjust offsets. A trial fills a
bin only when its measured PWM-to-EN phase lands there and the original
shutdown and recovery checks pass.

```bash
python3 -B test/hardware/shutdown/resolution.py model NEW_OUTPUT_DIRECTORY
python3 -B test/hardware/shutdown/resolution.py capture PORT PROFILE IMAGE_DIRECTORY NEW_OUTPUT_DIRECTORY
```

The second command opens the approved fixture's serial port and resets the
board. It verifies the linked firmware identity before running the waveform,
shutdown, recovery and mixed-timer trials. The verified image is loaded through
a separate authorized flash operation. Retain the raw UART alongside scored rows.

## Sanitizers

```bash
bash test/run_sanitizers.sh
bash test/run_tsan.sh
```

AddressSanitizer/UndefinedBehaviorSanitizer exercise the deterministic suite. ThreadSanitizer exercises the shared ISR/task status behavior with a mutex-backed host equivalent of the ESP32 critical section.

## Public examples

```bash
bash test/check_examples_host.sh
```

This is a strict host syntax gate only. It does not emulate MCPWM silicon.

## Release checks

```bash
bash test/check_release_contracts.sh
```

The release script checks version agreement, README sections, public examples,
pinned PlatformIO configuration and CI commands. Run the aggregate suite with
`sh test/run_host_checks.sh` to verify a deterministic source ZIP: the extracted
copy has no executable bits and runs the native, sanitizer, concurrency, example
and release checks. `GCC_CXX` and `CLANG_CXX` select genuine GNU GCC and Clang;
Apple's `g++` alias cannot substitute for the GNU GCC gate.

For a proposed release, supply the target version, planned publication date,
proposed tag and a release-notes file whose first line is its title. Run the
metadata mutations against a disposable copy with the same arguments.

```bash
bash test/check_release_contracts.sh --release VERSION DATE TAG NOTES_FILE
python3 -B test/test_release_metadata.py VERSION DATE TAG NOTES_FILE
```

These checks verify metadata. Final-commit CI and the applicable hardware and
publication gates are tracked separately in the release checklist.

Build the release references from a full Git commit SHA with
`python3 -B test/package_release.py COMMIT OUTPUT_DIRECTORY`. Run it with the
protected release toolchain, including PlatformIO Core 6.1.19 and both host compilers. The command
exports committed public blobs, runs the strict source ZIP check, and validates
the actual PlatformIO archive against the exported bytes. It also generates
reference archives for the two generated GitHub source formats and the Arduino
Library Manager ZIP, and reports archive digests and inventories.

`check_distribution.py` owns the complete GitHub file list and the PlatformIO
and Arduino projections. The PlatformIO manifest must list the same 21 public
files as the packager. Arduino Library Manager indexes the source without the
GitHub workflow and root dotfiles.

Use the LMB Harness v4.1.2 procedure in `RELEASE_DISTRIBUTION.md` for readiness,
publication and public verification. Normalize the raw PlatformIO archive with
the Harness before approval. Submit the normalized archive and the GitHub and
Arduino references to the protected distribution check. Record the exact commit,
final CI and the independent review before requesting artifact-bound owner
authorization. Confirm each public download after publication.

## Target compile

GitHub Actions contains PlatformIO compile gates for the ESP32-S3 reference board and every public ESP32-S3 example using `pio ci --project-conf platformio.ini --lib=.`.

## Evidence boundary

No host test proves:

- MCPWM fault latency on real silicon;
- BTS7960/IBT-2 truth tables;
- EN timing at the bridge pins;
- dead-time correctness at the power stage;
- regenerative current;
- hard-brake or dither current;
- thermal behavior;
- safe occupied-vehicle stopping distance.

Those remain physical validation gates.

## Repository validation

Documentation and style rules are checked during release validation rather than duplicated in repository-specific test code. Repository tests remain focused on library-specific behaviour, compatibility, release metadata, and examples.


The host example check syntax-checks all six examples and runs the actual
sketches for basic drive, braking, fault input, retune, capture freshness and coordinated
containment. The host mock injects failed coast, braking and retune operations, and a
failure on the second motor. The fault example is checked for an idle setup
before any explicit drive request.
