# async_fusion plugin for MADS

This is a Filter plugin for [MADS](https://github.com/MADS-NET/MADS). 

Estimates the planar pose (x, y, yaw) of a differential-drive robot with a
complementary filter in "chain + correction" form: the wheel encoders (`driver`)
and the gyro (`calibrated_imu`) are fused into a dead-reckoning chain, and the HTC
Vive tracker (`htc`) corrects its slow drift through a 3rd-order low-pass
c = H_LP{HTC − chain}. It is event-driven: one pose on `ego_state_1` for every
`driver` message, with the real Δt taken from the message timestamps. HTC samples
are compared with the chain at their own time, gated against outliers, and when
the HTC is lost the correction is held and the frame carries a warning.
Algorithm outline (flowchart with every formula, parameter and symbol):
[docs/algorithm_outline.pdf](docs/algorithm_outline.pdf).
Input and output messages: one sample each in [messages/](messages/)
(`driver.json`, `calibrated_imu.json`, `htc.json` in, `ego_state_1.json` out), and a
map of every field with type, unit, observed range and meaning in
[messages/messages_map.pdf](messages/messages_map.pdf).
Details, tuning and every output field: [AGENTS.md](AGENTS.md).

*Required MADS version: 3.0.0.*


## Why event-driven (asynchronous)

![Sampling times of the three inputs](docs/sampling_jitter.png)

The three inputs are not sampled on a common clock tick. The figure shows the
source timestamps (1 ms resolution) of an example recording of 68 s:

* **A, B: `driver`** is regular but not at its nominal rate: mean step 8.083 ms
  (123.7 Hz, not 125 Hz), sd 0.30 ms, with rare late steps up to 13 ms. A fixed 8 ms
  step would run the odometry clock 1% fast.
* **C: `calibrated_imu`** jitters: nominal 20 ms, sd 1.8 ms, 34% of the intervals off by
  2 ms or more, range 13 to 26 ms (up to 35% of the period). A fixed 20 ms step would
  integrate the gyro over the wrong interval.
* **C: rates are incommensurate**: IMU/driver period ratio 2.485, HTC/driver 12.38. No
  fixed multiple of the driver step lines up with the other two inputs, so a fixed-rate
  loop would pair every IMU and HTC sample with a driver step at a varying, unknown
  offset.

So the filter runs one step per `driver` message with the real Δt from the
timestamps, integrates the gyro over its own sample times (trapezoidal) and reads that
integral at the driver times by interpolation, and compares each HTC sample with the chain at the HTC sample's
own time. The figure is made by `docs/plot_sampling.py` from a JSONL replay
(`mads echo driver calibrated_imu htc --jsonl` while `mads play` runs):
`python docs/plot_sampling.py inputs.jsonl`.


## Supported platforms

Currently, the supported platforms are:

* **Linux** 
* **MacOS**
* **Windows**


## Installation

Linux and MacOS:

```bash
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build -j4
sudo cmake --install build
```

Windows:

```powershell
cmake -Bbuild -DCMAKE_INSTALL_PREFIX="$(mads -p)"
cmake --build build --config Release
cmake --install build --config Release
```


## INI settings

The plugin supports the following settings in the INI file:

```ini
[async_fusion]
sub_topic = ["driver", "calibrated_imu", "htc"]
pub_topic = "ego_state_1"
wheel_radius = 0.088            # [m]        required
wheel_base = 0.88               # [m]        required
imu = { sigma_gyro = 0.01 }     # [rad/s]    required; optional: bias [rad/s], max_age [s], scale [-]
# optional, shown at their defaults:
ticks_per_rev = 4096            # [ticks/rev]
xi_straight = 0.25              # sigma_E / sigma_G going straight
xi_turn = 4.0                   # sigma_E / sigma_G turning on the spot
rho_function = "tanh"           # f_rho: "tanh" or "gauss" (1 - exp(-(v/v_ref)^2))
rho_speed_ref = 0.05            # [m/s] v_ref of f_rho
fc_delta = 0.2                  # [Hz] attitude cutoff
fc_p = 0.2                      # [Hz] position cutoff
htc = { timeout = 0.25, gate_yaw = 0.15, gate_pos = 0.15, gate_pos_rate = 0.05, gate_resync = 2.0, init_samples = 3, coast_order = 0, lever_arm = [0.670, 0.31742], yaw_offset = 0.0 }
```

Meaning of every key (E = encoders, G = gyro):

| Key | Unit | Meaning |
|---|---|---|
| `wheel_radius` | m | wheel radius; one value for both wheels |
| `wheel_base` | m | distance between the two wheel contact points (use the *effective* value if the wheels scrub when turning) |
| `ticks_per_rev` | tick/rev | encoder ticks per wheel revolution |
| `imu.sigma_gyro` | rad/s | gyro noise standard deviation; sets how fast the HTC yaw gate widens with time |
| `imu.bias` | rad/s | gyro zero-rate bias b_G, subtracted from every sample. It usually changes between sessions: estimate it at standstill |
| `imu.scale` | – | gyro scale factor k_G, with ω_measured = k_G·ω + b_G |
| `imu.max_age` | s | a gyro sample farther than this from the driver instant is ignored (that step uses the encoders only); a larger gap between IMU samples restarts the gyro integral |
| `xi_straight` | – | ξ = σ_E/σ_G when driving straight: small ξ, the encoders dominate the heading |
| `xi_turn` | – | ξ when turning on the spot: large ξ, the gyro dominates |
| `rho_function`, `rho_speed_ref` | –, m/s | f_ρ(v): motion index from the mean wheel speed v; ρ → 0 at standstill, so the gyro (and its bias) is ignored when the robot does not move |
| `fc_delta` | Hz | cutoff of the heading correction: below it the HTC yaw wins, above it the encoder-gyro chain |
| `fc_p` | Hz | cutoff of the position correction (x and y) |
| `htc.timeout` | s | no accepted HTC sample for this long: the correction coasts and the frame carries a warning |
| `htc.gate_yaw` | rad | outlier gate on the yaw innovation (widens with time by 3·`sigma_gyro`·T) |
| `htc.gate_pos`, `htc.gate_pos_rate` | m, m/s | outlier gate on the position innovation, widening by `gate_pos_rate`·T |
| `htc.gate_resync` | s | after rejecting for this long, the next HTC sample is accepted anyway |
| `htc.init_samples` | – | consecutive consistent HTC samples needed before the correction starts |
| `htc.coast_order` | – | HTC lost: 0 holds the correction, 1 and 2 extrapolate it |
| `htc.lever_arm` | m | [d_x, d_y]: position of the tracker relative to the wheel midpoint, in the tracker frame. The pose is read from `Htracker_raw` and moved to the midpoint: p = p_raw − R·[d_x, d_y, 0] |
| `htc.yaw_offset` | rad | mounting yaw α of the tracker: robot heading = tracker yaw + α |

The geometry and sensor keys (`wheel_radius`, `wheel_base`, `imu.bias`, `imu.scale`,
`htc.lever_arm`, `htc.yaw_offset`) describe the robot and should be calibrated on it;
the others tune the filter.

`wheel_radius`, `wheel_base` and `imu.sigma_gyro` are required; a missing or
invalid key makes the first `load_data()` return `critical` (the agent stops with
the list of wrong keys). The other settings are optional and fall back to the
defaults above.




## Executable demo

`async_fusion.exe` (in `build/Release` on Windows) runs the self-checking tests:
parsing, timing checks, odometry, gyro integration, HTC yaw and unwrap, the
low-pass, the complementary filter, latency, gate, timeout and initialisation.
It prints one `OK`/`FAIL` line per check and exits non-zero on any failure
(`ctest --test-dir build -C Release` runs it too). The tests are in
`src/async_fusion_tests.hpp`.

`async_fusion.exe --replay inputs.jsonl [key=value ...] [--drop-htc FROM:TO ...]`
replays a recording made with `mads echo driver calibrated_imu htc --jsonl` through
the plugin, without a broker, and prints every published frame as a JSON line:
used for the offline tuning.

---