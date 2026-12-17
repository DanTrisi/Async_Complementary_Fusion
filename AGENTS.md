# async_fusion — working notes for AI coding agents

This is a **MADS filter plugin** written in C++17.

Framework context — the plugin lifecycle, the order in which the host agent
calls each method, what every return value does, how settings reach the plugin,
topics, blobs, testing, deployment and protocol migration — is in the
`mads-plugin` skill under [`.claude/skills/mads-plugin/`](.claude/skills/mads-plugin/SKILL.md).
**Read `SKILL.md` before changing plugin code**, and follow its `reference/`
files rather than inferring host behaviour from the template comments.

Regenerate that skill for a newer MADS with `mads plugin --update`.

## This plugin

This plugin estimates the planar pose of the walker by fusing the wheel
encoders (`driver`), the gyro (`calibrated_imu`) and the HTC Vive tracker
(`htc`). It is event-driven : each `driver` message triggers one step
and one publish on `ego_state_1`; IMU and HTC messages only update internal
state (`load_data` returns `retry`). Time comes from `timestamp.$date` of each
message, never from the arrival time or `timecode`.

Status: complete (steps 1-7). Complementary filter in "chain + correction" form
(slides 20-35). The chain is the encoder-gyro dead reckoning; the published pose
is chain + c, with c = H_LP{HTC − chain} for yaw, x and y, H_LP the low-pass of a
3rd-order Butterworth pair in state variables, integrated with the real dt.
Order of a driver step = course outline: relative attitude δ^EG (5), attitude
correction c_δ (6), position x^E, y^E with the mean fused heading
δ̄^F_k = (δ^F_{k−1} + δ^F_k)/2 (7), position corrections c_x, c_y (8, 9), fused pose
q^F = q^E + c_q (10). An HTC sample with t_{k−1} < t_H ≤ t_k is gated against a
provisional position at t_k (heading with c_{δ,k−1}, < 1 µm off); its position
innovation is then recomputed on the final x^E_k, y^E_k. Flowchart with every
formula and parameter: `docs/algorithm_outline.pdf` (source `docs/algorithm_outline.tex`,
build with `pdflatex algorithm_outline.tex`).
Why event-driven: `docs/sampling_jitter.png` (made by `docs/plot_sampling.py` from a
JSONL replay of test_3.bag), shown and explained in README.md.
HTC branch (step 6): the chain of the last 1 s is buffered and the innovation
HTC − chain is taken at the HTC sample's own time (latency-proof); an outlier gate
compares each innovation with the last accepted one; with no accepted sample for
`htc.timeout` the correction coasts (d − c = 0) and the frame carries a warning;
the correction starts after `htc.init_samples` consistent samples. Cutoffs tuned
on test_3.bag (step 7, see "Tuning"). The math is in
[`src/async_fusion.hpp`](src/async_fusion.hpp) (class `AsyncFusion`, no MADS, no JSON);
`src/async_fusion.cpp` is the shell: parsing, timing checks, output, and the short
test `main()`. The tests are in `src/async_fusion_tests.hpp` (namespace `af_test`, one
function per group, run by `af_test::run_all()`), the `--replay` mode in
`src/async_fusion_replay.hpp`. Both are included at the end of `async_fusion.cpp`,
not compiled on their own, because they use its file-static parsing helpers.

- Behavior: **filter** — host agent `mads filter`
- Class: `Async_fusionPlugin` in [`src/async_fusion.cpp`](src/async_fusion.cpp)
- Driver name: `async_fusion` — must stay equal to the CMake target name, so that `kind()` and the file stem agree
- INI section: `[async_fusion]` (or whatever `-n` selects at run time)

## Parameters

`wheel_radius`, `wheel_base` and `imu.sigma_gyro` are required; the others are
optional. If a required key is missing, or any key is not a number or out of its
range (> 0 unless stated), `info()` shows `ERROR` and the first `load_data()`
returns `critical`.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `wheel_radius` | number | required | wheel radius [m] (nominal 0.088; calibrated 2026-12: 0.0886) |
| `wheel_base` | number | required | distance between the wheels [m] (nominal 0.88; calibrated, effective: 0.8999) |
| `ticks_per_rev` | number | 4096 | number of encoder ticks per revolution [ticks/rev] (4096) |
| `imu.sigma_gyro` | number | required | gyro noise std dev [rad/s] (0.01); `imu = { sigma_gyro = 0.01 }` in the INI. Sets how fast the yaw gate widens (3σ·T); ξ is set by `xi_straight`/`xi_turn`, since the slides leave f_ξ free |
| `imu.bias` | number, any sign | 0 | gyro zero-rate bias b_G [rad/s], subtracted from every sample (≈ 4e-4 at rest on test_3, −0.0424 in the 2026-12 session: it changes between sessions) |
| `imu.scale` | number | 1 | gyro scale k_G: ω_m = k_G·ω + b_G, so Δδ^G = (∫ω_m − b_G·Δt)/k_G (1.0297 in the 2026-12 calibration) |
| `imu.max_age` | number | 0.1 | [s] a gyro sample farther than this from the driver instant is lost: that step uses the encoders only; a gap or jump larger than this between IMU samples restarts the gyro integral |
| `xi_straight` | number ≥ 0 | 0.25 | ξ_R = σ_E/σ_G on a straight path (μ = 0): encoders weigh 94 % |
| `xi_turn` | number ≥ 0 | 4 | ξ_R turning on the spot (μ = 1): gyro weighs 94 % |
| `fc_delta` | number | 0.2 | [Hz] cutoff of the attitude correction: below it the HTC yaw wins, above it the chain |
| `fc_p` | number | 0.2 | [Hz] cutoff of the position correction (x and y) |
| `htc.timeout` | number | 0.25 | [s] no accepted HTC sample for this long: the correction coasts (`htc.stale`, warning). Also the window within which an older HTC timestamp is a duplicate rather than a time jump |
| `htc.gate_yaw` | number | 0.15 | [rad] gate: \|d_δ − d_δ,last\| ≤ gate_yaw + 3·sigma_gyro·T, T = time since the last accepted sample |
| `htc.gate_pos` | number | 0.15 | [m] gate: \|d_p − d_p,last\| ≤ gate_pos + gate_pos_rate·T |
| `htc.gate_pos_rate` | number ≥ 0 | 0.05 | [m/s] growth of the position gate with T |
| `htc.gate_resync` | number | 2 | [s] after rejecting for this long, the next sample is accepted anyway (the chain is the one more likely wrong) |
| `htc.init_samples` | integer ≥ 1 | 3 | consecutive samples within the gate needed before the correction starts (the pose jumps onto the HTC) |
| `htc.coast_order` | 0, 1, 2 | 0 | HTC lost: 0 holds c; 1 extrapolates it with the learnt drift rate z2; 2 also with z3 |
| `htc.lever_arm` | [d_x, d_y] | [0.670, 0.31742] | [m] tracker position from the wheel midpoint, in the tracker frame. The HTC sample is read from `Htracker_raw` (the tracker) and moved to the midpoint: p = p_raw − R·[d_x, d_y, 0]. The default is the lever arm the robot uses for `Htracker`, so it reproduces `Htracker` (to 1e-7 m on test_3). The 2026-12 calibration found it wrong: [0.5285, 0.3960] |
| `htc.yaw_offset` | number, \|·\| ≤ π | 0 | [rad] mounting yaw α of the tracker: robot heading = tracker yaw + α (0.1166 = 6.68° in the 2026-12 calibration) |
| `rho_speed_ref` | number | 0.05 | [m/s] v_ref of f_ρ: mean wheel speed v at which ρ = 0.76 (tanh) or 0.63 (gauss); ρ → 0 standing, so the gyro is ignored at rest. mads.ini: 0.125 with gauss (s₀ = 1 mm per 8 ms step) |
| `rho_function` | string | "tanh" | f_ρ: `"tanh"` → ρ = tanh(v/v_ref), linear near 0; `"gauss"` → ρ = 1 − exp(−(v/v_ref)²), flat near 0, so the 1-tick quantisation (0.135 mm per step) gives ρ ≈ 0.02 instead of 0.33. mads.ini uses `"gauss"` |

Attitude fusion of one driver step: μ = |Δs_R − Δs_L| / (|Δs_R| + |Δs_L| + ε),
ρ = tanh(v / rho_speed_ref) or 1 − exp(−(v / rho_speed_ref)²) (`rho_function`), with
v = (|Δs_R| + |Δs_L|)/(2Δt) (absolute values: ρ stays > 0 spinning on the spot),
ξ = ρ·(xi_straight + (xi_turn − xi_straight)·μ),
Δδ^EG = Δδ^E/(1+ξ²) + ξ²·Δδ^G/(1+ξ²). Δδ^G is the trapezoidal integral of
(ω_m − b_G)/k_G between the two driver instants, interpolated on the IMU sample times.

The calibrated values (wheel radius and base, gyro bias and scale, HTC lever arm and
yaw offset) come from `Robot Parameters Calibration/calibration_report.pdf` in the project
repo (RPA_De_Cecco_MADS_Project), made with its `scripts/calibrate_odometry.py` from
three bags (straight, spin on the spot, circle) against the HTC.

Also set in `[async_fusion]`: `sub_topic = ["driver", "calibrated_imu", "htc"]`,
`pub_topic = "ego_state_1"`. No `period` (free run). The `htc` keys go in one
inline table: `htc = { timeout = 0.25, gate_yaw = 0.15 }`; the missing ones keep
their defaults.

## Output frames

Message samples and field map: `messages/` holds one real message per topic
(`driver.json`, `calibrated_imu.json`, `htc.json`; `ego_state_1.json` is frame 3005 of
the test_3.bag replay with fc_delta 0.03, fc_p 0.01, gauss) and `messages_map.pdf`
(source `messages_map.tex`, build with `pdflatex messages_map.tex`), which lists every
field of the 3 inputs and of the output, marks the fields the plugin reads and shows
which symbol each becomes. Keep it in sync when an output field changes.

Topic: `ego_state_1`, one frame per valid `driver` message. No frame (and the
pose restarts from 0) on the first driver, after a time jump (|dt| > 1 s) and
after an encoder jump (> 1024 ticks in one step); the last two also emit an
`error` on `agent_event`. An `htc` or `calibrated_imu` message that is malformed,
duplicated or out of order (or an HTC sample whose x axis is within 30° of vertical)
is ignored with an `error` event. An HTC sample rejected by the gate is not an
error: it is counted in `htc.n_rejected`. While the HTC is lost (`htc.stale`)
the frame is published as a `warning` ("HTC lost for ... s"). The pose starts in
the odometry frame at (0, 0, 0) and jumps to the HTC arena frame when the
correction starts.

| Field | Type | Unit | Meaning |
|---|---|---|---|
| `pose.x`, `pose.y` | number | m | fused position of the wheel midpoint: arena (HTC) frame from the first HTC sample on, odometry frame (starting at 0) before it |
| `pose.yaw` | number | rad | fused heading δ̂ = δ^EG + c_δ, counter-clockwise positive, **not wrapped** |
| `chain.x`, `.y`, `.yaw` | number | m, rad | encoder-gyro dead reckoning; its position is integrated with the corrected heading, so it lives in the arena frame too |
| `correction.on` | bool | — | false until `htc.init_samples` consistent HTC samples (after a start or a reset) |
| `correction.x`, `.y`, `.yaw` | number | m, rad | c = pose − chain |
| `odom.ds` | number | m | displacement of the wheel midpoint in the last step |
| `odom.d_delta` | number | rad | heading change in the last step, from the encoders |
| `attitude.d_delta_E`, `.d_delta_G`, `.d_delta_EG` | number | rad | encoder, gyro (bias removed, 0 without gyro) and fused heading change of the last step; `pose.yaw` integrates `d_delta_EG` |
| `attitude.mu`, `.rho`, `.xi`, `.w_gyro` | number | — | maneuver index, motion index, ξ_R and gyro weight ξ²/(1+ξ²) of the last step |
| `attitude.gyro_ok` | bool | — | a valid gyro increment was used in the last step |
| `htc.x`, `htc.y` | number | m | last received HTC sample: wheel midpoint computed from `Htracker_raw` with `htc.lever_arm`, arena frame. Absent until the first sample |
| `htc.yaw` | number | rad | its yaw atan2(R10, R00), **unwrapped** (continuous across ±π); never `attitude[2]` |
| `htc.age` | number | s | this driver's time minus the time of the last **accepted** sample |
| `htc.stale` | bool | — | age > `htc.timeout`: the correction is coasting |
| `htc.accepted` | bool | — | the last received sample passed the gate |
| `htc.n_accepted`, `.n_rejected`, `.n_resyncs` | integer | — | totals since the last reset (test_3: 679 / 3 / 0) |
| `t` | number | s | time of this driver message, seconds since local midnight |
| `dt` | number | s | time since the previous driver message (midnight wrap handled) |
| `n_imu` | integer | — | valid IMU messages received since the previous driver |
| `n_htc` | integer | — | valid HTC messages received since the previous driver |
| `agent_id` | string | — | present when the agent has an id |
| `timestamp`, `timecode` | object, number | — | copied from the driver message, so a bag replay keeps the bag's time |

## Tuning (step 7, test_3.bag)

Offline: `async_fusion.exe --replay inputs.jsonl [key=value ...] [--drop-htc FROM:TO ...]`
feeds a recording of `driver`, `calibrated_imu` and `htc`
(`mads echo driver calibrated_imu htc --jsonl > inputs.jsonl`) to the plugin
without a broker and prints every frame as a JSON line (whole bag in ~1 s).
Grid fc_delta × fc_p ∈ {0.02, 0.05, 0.1, 0.2, 0.5} Hz, scored on RMS error vs HTC,
step-to-step jitter of the correction and the error after five 5 s HTC outages:

| fc_delta / fc_p [Hz] | pos RMS [cm] | yaw RMS [°] | correction jitter [mm/step] | after 5 s outage [cm / °] |
|---|---|---|---|---|
| 0.05 / 0.05 | 7.9 | 3.18 | 0.43 | 23.6 / 4.7 |
| **0.2 / 0.2** | **3.4** | **2.13** | **0.72** | **16.4 / 3.2** |
| 0.5 / 0.5 | 2.5 | 1.60 | 1.08 | 16.4 / 3.2 |
| fuse_filter (ego_state_2, its ini) | 12.2 | 3.24 | — | — |

mads.ini uses the colleague's fuse_filter cutoffs, 0.03 / 0.01 Hz (smoother, HTC only
on slow drift: 11.9 cm / 3.3° RMS vs HTC), so the two plugins can be compared at equal
cutoffs; the plugin defaults stay 0.2 / 0.2 Hz.
0.2 Hz was chosen as default: most of the gain, the correction stays smooth (max 2.6 mm per
step), and the chain still dominates above 0.2 Hz. Higher cutoffs track the HTC
noise more closely. Holding c during outages (`coast_order = 0`) beat extrapolating
it 4×: on this bag z2 learns the HTC's slow ±15° wander, not a chain drift.
f_ρ: on test_3 the choice is invisible in the result. Encoders and gyro differ by
only ~1° over 10 s (818° turned in 68 s), tanh and gauss chains by 0.1–0.2°, under
the HTC's own ±2–3° wander; pose and outage errors are equal to 0.05°. Gauss
(s₀ = 1 mm) is used for its behaviour at rest (gyro weight 0.012 vs 0.018 standing).
On the bag the HTC timestamps show no measurable latency (the innovation is the
smoothest at τ = 0), so the latency buffer is a safeguard, not a gain here.

## Conventions for this project

- C++17, built with CMake; LLVM formatting, two-space indent.
- `CamelCase` for classes and namespaces, `snake_case` for methods and
  variables, `_leading_underscore` for private members, declared last.
- Do not add third-party dependencies without asking. `nlohmann/json` is
  already available, and the plugin base classes also provide a `SerialPort`
  helper in `serialport.hpp`.
- All plugin logic must be reachable from the test `main()` at the bottom of
  the source file, and that test must be deterministic and self-checking:
  assert on both the returned status and the payload, and exit non-zero on
  failure. New checks go in a `test_*()` group in `src/async_fusion_tests.hpp`
  (add the group to `run_all()`), not in `main()`.
- An exception must never escape a plugin method: catch it, set `_error` and
  return `return_type::error`.
- Never block, sleep or busy-wait inside a plugin method.

## Build and test

Windows (multi-config generator, so `--config Release`):

```powershell
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build --config Release
.\build\Release\async_fusion.exe            # the standalone test driver (exit != 0 on failure)
ctest --test-dir build -C Release            # same tests through CTest
.\build\Release\async_fusion.exe --replay inputs.jsonl fc_p=0.1   # offline replay, see Tuning
mads inspect_plugin build/Release/async_fusion.plugin
mads filter build/Release/async_fusion.plugin -n async_fusion
```
