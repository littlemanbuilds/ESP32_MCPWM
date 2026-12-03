# ESP32_MCPWM release checklist

Target release **2.2.0**. Proposed publication **2026-12-04**. Confirm the date before final commit qualification and requalify the metadata if the publication date changes.

Publication requires final-commit CI, artifact-bound owner authorization and independent verification of the public distributions. Checked source, API, example and documentation items record earlier review of the relevant source and examples.

## Release preparation

- [x] Verify version string, numeric macros and both package manifests agree on 2.2.0.
- [x] Verify README current version and migration direction.
- [x] Verify one dated v2.2.0 changelog entry and an empty `[Unreleased]` section. Preserve v2.1.2 and earlier entries.
- [ ] Confirm the actual publication date, proposed tag and final release notes against both manifests before tagging.
- [ ] Verify default behavior against v2.1.2 and review the opt-in configuration and its regression evidence.
- [ ] Verify the complete Git index and final tree against the public source inventory.

## Distribution

Use the artifact-bound LMB Harness v4.1.2 release procedure. The destinations
are GitHub release `littlemanbuilds/ESP32_MCPWM` at `v2.2.0`, PlatformIO
Registry library `littlemanbuilds/ESP32_MCPWM` at `2.2.0`, and Arduino
Library Manager library `ESP32_MCPWM` at `2.2.0` via GitHub tag indexing.
The release uses GitHub's generated source archives.

- [ ] Build and verify the exact commit's GitHub ZIP and tarball, PlatformIO Core 6.1.19 archive, and Arduino reference ZIP against the positive inventories.
- [ ] Normalize the PlatformIO archive through the Harness and record each approved archive's size, SHA-256, packager and file hashes.
- [ ] Record exact final-commit CI and independent readiness acceptance against the approved artifacts and destination identities.
- [ ] Obtain the owner's exact artifact-bound authorization before public tagging, release creation or upload.
- [ ] Verify the public GitHub tag and release, generated source ZIP and tarball, and PlatformIO Registry version metadata and actual download against the approved files and content.
- [ ] Verify the indexed Arduino Library Manager download when available. Keep final acceptance open while indexing is pending.
- [ ] Obtain independent acceptance of the actual public downloads. Stop on a distribution mismatch and apply the Harness incident procedure.

## Source and API

- [x] Positive v1 drive calls remain source-compatible.
- [x] Zero drive requests do not choose an implicit physical stop mode.
- [x] `coast()`, `disableOutputs()`, hard brake and dither brake are explicit.
- [x] Software fault default is `DisableOutputs`, not hard brake.
- [x] Software fault observer is documented and implemented as scheduler-dependent.
- [x] MCPWM peripheral hardware fault configuration is separate from the software observer.
- [x] ISR/task shared state uses defined critical-section synchronization.
- [x] Setup/start/stop/output/frequency operations return structured results.
- [x] Custom-driver mandatory methods and unsupported optional defaults are regression-tested.
- [x] Stale dither writes are linearized against newer completed commands.
- [x] Repeated-setup containment failures take precedence over new validation errors.
- [x] Failed dither work terminates and reports contained/uncertain state truthfully.
- [x] Failed dither timer scheduling preserves `TimerFailed` and leaves no future phase queued.
- [x] Runtime frequency changes publish quiet/uncertain state and same-frequency requests are unchanged success.
- [x] `changed` is literal for principal idempotent output/lifecycle states.
- [x] `status()` and `readback()` expose only states/readbacks the implementation can justify.
- [x] `forceOutputs()` is disabled unless the commissioning build macro is explicitly enabled.

- [x] Invalid timer/A/B mappings and resource conflicts are rejected before fresh setup alters hardware.
- [x] Ownership is retained through stop and failed cleanup; successful teardown disconnects routes before reuse, and failed destruction quarantines resources.
- [x] Hardware-fault configurations exclude other owners of the same MCPWM unit.
- [x] Failed recovery blocks energizing commands until successful quiet recovery; newer fault assertions and pending notifications are preserved.
- [x] Enabled commissioning requires a running, recovered timer and reports raw command state and write uncertainty.
- [x] Legacy deadtime counts are forwarded unchanged and bounded to 0..65535.
- [x] Existing enum values and version alias are retained alongside appended diagnostics.

## Documentation and examples

- [x] README follows the introduction / contents / installation / beginner path / technical reference / testing / migration flow.
- [x] README has a dedicated physical-validation section and clear evidence boundary.
- [x] All source and example files use Doxygen file headers.
- [x] Public/private function contracts describe parameters, returns and safety boundaries.
- [x] Original source/example creation dates are preserved and all public source files and examples were reviewed.
- [x] Existing six-example progression is retained.
- [x] Example GPIO choices remain appropriate for the ESP32-S3 DevKitC-1 teaching target.
- [x] Fault example identifies `pollFaults()` as software-deferred containment and requires successful recovery before a separate drive command.
- [x] `keywords.txt` and package metadata match the v2 public API.

## Automated validation

The shutdown correction passed strict C++11 GNU GCC and Clang tests, ASan/UBSan,
TSan, the exact released-backend negative regression, both ESP32-S3 SDK builds
and the pinned current SDK smoke sketch and six examples.

- [ ] `final-source-zip` — exact final source ZIP unpacked and validated, including host checks and release contracts.
- [ ] `final-registry-package` — exact final PlatformIO archive reviewed for public files, contents and package version.
- [ ] `final-remote-ci` — host and source ZIP checks, both pinned ESP32-S3 smoke builds and all six public examples pass on the exact final commit with Python 3.11 and PlatformIO Core 6.1.19.

## Isolated ESP32-S3 bench

The previous exact dual-SDK candidate passed scoped fresh-drive, 982/983/1015,
GPIO lifecycle and active GPIO18 mixed-timer observations. The hardened
supplemental images retained this evidence and measured direct reversal and
valid dither transitions on both pinned SDKs. The supplemental bench also
recorded output truth tables, peer conflicts and reuse, dead-time and hardware
fault actions, public capture limits, and bounded software-fault and API timing.

Rising, falling and both-edge capture were exercised at 1 and 20 kHz on both
SDKs. At 50 kHz on the current SDK, 1,718 observed both-edge transitions yielded
1,717 callbacks after the initial edge. At 100 kHz on the legacy SDK, 5,092
transitions yielded 3,369 callbacks. The current SDK's 100 kHz analyser
acquisition completed, but the fixture's UART status reply did not arrive, so
no callback count was established. The last interval may remain readable after
the signal stops. Use the capture sequence to detect a newly measured interval.
The tested rates describe the isolated workload and establish no lossless range.
Consumer-specific scheduler and powered-system validation remain integration
gates. Final-commit and distribution verification remain release gates.

Earlier logic-only observations include center-aligned 20 kHz steady PWM, immediate 16 Hz timer reuse, EN-less running-retune rejection, software and peripheral fault transitions, and GPIO teardown. Separate destruction-marker captures showed EN and each PWM pin low in the observed windows. The 500 kHz percentage midpoint passed in up- and down-count modes with operator-reported 2.000 µs period and 1.000 µs HIGH on PWM B. These observations cover the captured windows and setup only, including no measurement of pull-down strength or simultaneous three-pin release.

Independently verify the applicability of v2.1.1 observations to the legacy
path. The broader qualification items retain their original scope.

- [x] `hw-shutdown-20khz` — isolated 20 kHz center-aligned ESP32-S3 GPIO qualification passed 179 shutdown transitions on Arduino-ESP32 2.0.17 and 168 on 3.3.8. Observed latest post-EN rises were 2.7125 µs and 0.7625 µs respectively. These are sample maxima for the scored GPIO windows.

- [x] `hw-high-resolution-20khz` — retained dual-SDK fine-duty, narrow-pulse, mixed-timer and recovery observations. The supplemental images repeated the channel-subset controls.
- [x] `hw-fresh-drive-admission` — retained exact-image first-drive, coast, STOP/start, repeated setup and fault recovery evidence for unchanged admission paths. The original 1015 failure remains in the historical record. The hardened images separately exercised direct reversal in both directions and resolution profiles.
- [x] `hw-output` — observed GPIO drive, coast, disable, brake, dither and endpoint states, with and without EN. At 500 kHz up/down alignment, the current image produced a 2.000 µs period and 1.000 µs HIGH at logical 512. Logical 511 yielded no pulse.
- [x] `hw-reuse` — retained low-frequency GPIO reuse evidence and acquired supplemental resource conflicts, teardown, 16 Hz reacquisition, stopped and fault-active commissioning rejection and fault-clear rejection while asserted. HAL-injected failure cases remain qualified in the host model.
- [x] `hw-transitions` — hardened direct reversal passed within the sampled logic-level bounds. In six dual-HIGH EN-less STOP captures per SDK, B fell five to seven nominal samples after A on 2.0.17 and five samples after A on 3.3.8. Both legacy pads stayed LOW through start until a fresh drive command. Paired legacy coast observations remain separate.
- [x] `hw-deadtime` — observed complementary GPIO gaps for RED/FED pairs 12/18 and 60/90 at 16 kHz-class and 20 kHz carrier settings on both pinned SDKs. These are legacy counts, with sample-based timing.
- [x] `hw-peripheral-fault` — observed Hold, ForceLow and ForceHigh in cycle-by-cycle and one-shot modes, with driver rejection during assertion and the configured automatic or explicit recovery at the generator.
- [x] `hw-software-fault` — verified handling when serviced and characterized assertion, poll entry and GPIO response on both SDKs within the applied fixture loads. The 144-trial legacy follow-up covered immediate polling, a 10 ms deferral and a 10 ms deferral with deterministic CPU work. In four withheld-poll trials, PWM and EN remained active after software had observed the fault. The application serviced it 95–98 ms after assertion. Each application must define and verify its own worst-case polling workload and response deadline.

## Powered-system integration

These checks require the actual bridge, motor, power supply or machine safety circuit. They do not apply to the USB-only bench setup. Their release disposition remains open until the operator and independent reviewer confirm the applicable scope under the release policy.

- [ ] `system-energy` — validate braking and dither current and regeneration with the actual bridge and motor.
- [ ] `system-disable` — validate the independent emergency stop and bridge-disable hardware on the intended machine.
