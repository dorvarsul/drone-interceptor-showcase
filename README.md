# Deterministic C++23 & MuJoCo Quadcopter Interceptor

A real-time, classically architected guidance, navigation, and control (GNC) simulation engine written in **C++23** and **MuJoCo**, achieving **~2,500× real-time** closed-loop Monte-Carlo execution with **zero dynamic heap allocations** in the 400 Hz control loop.

Instead of learned policies, every flight-critical layer uses explicit first-principles aerospace mathematics, strict contract boundaries (`std::expected`), limit-aware optimal guidance, a 3-model Interacting Multiple Model (IMM) target tracker, and portable cross-platform seeded determinism.

---

## Visual Showcase

| **3D Intercept Telemetry & Pursuit** | **Sinusoidal Target Tracking Trace** |
| :---: | :---: |
| ![Simulation Telemetry Sync](docs/media/sim_telemetry_sync.gif) | ![Trajectory Tracking Trace](docs/media/trajectory_tracking_trace.png) |

| **Monte-Carlo Batch Distributions** | **Guidance & Estimation Architecture** |
| :---: | :---: |
| ![Monte Carlo Distributions](docs/media/mc_distributions.png) | ![GNC Concepts](docs/media/gnc_concepts_visual.png) |

| **Observers, DOB Wind Rejection & Diversified Evasive Pursuit Telemetry** |
| :---: |
| ![Observer and DOB Telemetry](docs/media/observer_dob_telemetry.png) |

| **Closed-Loop ReactiveEvader (IMU + Degraded Seeker)** | **Live Manual Target Control (`interceptor_capi`)** |
| :---: | :---: |
| ![ReactiveEvader Pursuit](docs/media/reactive_evader_pursuit.gif) | ![Manual Target Chase](docs/media/manual_target_chase.gif) |

> *Top & Middle: 3D MuJoCo replay, sinusoidal tracking, Monte-Carlo KPI distributions, architecture, and 400 Hz multi-family IMU/DOB/IMM telemetry (`< 1°` `AttitudeObserver` error). Bottom: MuJoCo 3D pursuit + live telemetry showing a closed-loop `ReactiveEvader` terminal dodge (`R <= 6.5 m`, IMM `P(Singer)` surging to `0.95`, `0.042 m` hit under degraded seeker + biased IMU) and live manual target steering via `scripts/play_target.py` (`0.126 m` hit).*

---

## Key Verified Metrics (`--trials 1000 --seed 0`, 10-Seed `10,000`-Flight Sweeps & `--diverse` 9-Family Suite)

| Metric | Target | Measured Result |
| :--- | :--- | :--- |
| **Monte-Carlo Throughput** | Real-time capable | **2,074× real-time** (`10,000` flights in **16.45 s** wall, **1.64 ms/trial**; `1,000` in **1.64 s**) |
| **Mission Success Rate** | ≥ 90.0% | **94.8%** (`948/1,000` seed 0; **99.8%** airborne; **9,461/10,000 = 94.61%** across `seeds 0..9`, **99.88%** airborne) |
| **Diversified 9-Family MC (`--diverse`)** | ≥ 90.0% across all target kinematics | **97.05%** (`9,705/10,000` across `seeds 0..9`; **99.61%** airborne; **9,631/10,000 = 96.31%** / **98.81%** airborne under combined degraded sensing + biased IMU; `6/6` diverse probes PASS) |
| **Command Saturation Compliance** | ≤ 5% flight time | **97.1%** (`seed=0`; **97.59%** across `10,000` trials; **96.53%** across `--diverse` `10,000`; **11/11** stress + **6/6** diverse PASS) |
| **Median Hit Miss Distance** | ≤ 1.05 m | **~0.006 m** (single-digit mm median across 1,000 trials) |
| **Max Airborne Target Speed** | ≥ 83.6 km/h | **83.9 km/h** (`varying_speed_crossing_84kmh`; **0.006 m** miss, **0.0%** sat) |
| **Realistic Sensing + 6-Axis IMU** | Dropouts + Clutter + FoV + Biased IMU | **945/1,000 (94.5%)** baseline (`99.4%` airborne) and **9,631/10,000 (96.31%)** `--diverse` (`98.81%` airborne, `1,953× RTF`) |
| **400 Hz Loop Tick Latency** | < 2,500 µs budget | **4.50 µs median** (`5.78 µs` mean, `10.10 µs` p99 on desktop CPU) |
| **Hot-Loop Heap Allocations** | Strictly 0 | **0 C++ (`new`) and 0 MuJoCo (`mju_user_malloc`) allocations** (with gusty wind + sensor + IMU + observers + `ReactiveEvader`) |
| **Unit & Integration Tests** | 100% deterministic | **138/138** Catch2/CTest cases (Debug & Release, IMU, observers, DOB, diverse targets, multi-seed, TSan, fuzz regression) |

---

## Engineering Highlights & Code Excerpts

Key source excerpts are included under [`snippets/`](snippets/) to illustrate the C++23 engineering patterns powering the full engine:

1. **Zero-Allocation Hot Loop Verification ([`snippets/test_zero_alloc.cpp`](snippets/test_zero_alloc.cpp))**
   - Intercepts global C++ `operator new` / `delete` and MuJoCo's `mju_user_malloc` in a dedicated unsanitized test target (`interceptor_zero_alloc_tests`) around a 400 Hz closed-loop run with `ImmFilter`, limit-aware `OGL`, `realistic_sensor_params()`, and `gusty()` wind — proving strictly zero heap allocations from takeoff to intercept.

2. **Cross-Platform IEEE-754 PRNG ([`snippets/rng.hpp`](snippets/rng.hpp), [`snippets/rng.cpp`](snippets/rng.cpp))**
   - Replaces implementation-defined `<random>` distributions with portable IEEE-754 `uniform_01`, stateless Box-Muller `normal01`, `bernoulli`, and `weighted_index` layered on deterministic `FNV-1a + SplitMix64 + std::mt19937_64` streams (`RngFactory::derive_stream`).

3. **Limit-Aware Singer OGL + 3-Model IMM + Closed-Loop `AttitudeObserver` & `DisturbanceObserver` ([`snippets/attitude_observer.hpp`](snippets/attitude_observer.hpp), [`snippets/disturbance_observer.hpp`](snippets/disturbance_observer.hpp))**
   - Blends CV, CA, and Singer target models with velocity/yaw-aided $SO(3)$ PI `AttitudeObserver` gyro-bias estimation (`NoisyImuModel`), outer-loop `DisturbanceObserver` (with saturation anti-windup freeze), sequential LOS-rate (`[az_dot, el_dot]`) & passive angle-only updates, fixed-buffer M-of-N track confirmation (`2-of-3` + `6`-frame NIS re-acquisition), and 3-DOF NIS clutter gating (`chi2 <= 25.0`).
   - Couples Singer-decayed target-acceleration ZEM with slow-closing horizon expansion, soft-terminal / juke LQ effort regularization (`effort_regularization_tau_s = 0.115 s`, `juke_damping_tau_s = 0.08 s`), yaw-aware differential flatness (`seeker_yaw_pointing` + linear drag feed-forward + DOB), and an ownship altitude-floor guard (`min_altitude_agl_m = 0.30 m`) without masking saturation from `AccelerationCommandLimiter`.

4. **Diversified Target Kinematics & Live Interactive Piloting ([`snippets/trajectories.hpp`](snippets/trajectories.hpp), [`snippets/c_api.h`](snippets/c_api.h))**
   - Supports 9 deterministic and closed-loop target families (`Static`, `Linear`, `Sinusoidal`, `VaryingSpeed`, `ConstantTurn`, fixed-capacity `StepJink`, `FigureEight`, $C^1$ terrain-skim `DiveAttack`, spline `Waypoint`, and closed-loop `ReactiveEvader`) alongside a shared `interceptor_capi` C ABI letting an operator fly the target drone live with a **PS5 DualSense controller** or keyboard (`play_target.py`) and export flights straight to deterministic C++ waypoint scenarios.

5. **Realistic Degraded Sensor & 6-Axis IMU Simulation (`noisy_sensor.hpp`, `imu_sensor.hpp`)**
   - Models finite update rates, zero-allocation circular-buffer latency jitter, body-frame azimuth/elevation FoV gating with camera mount pitch, max-range cutoff, packet dropouts, uniform clutter, noisy LOS angular rates, and seeded turn-on bias + white noise on accelerometer & gyro axes.

6. **Zero-Drift Multi-Rate Scheduler & Fail-Loud Contracts ([`snippets/scheduler.hpp`](snippets/scheduler.hpp), [`snippets/guards.hpp`](snippets/guards.hpp))**
   - Integer-period C++23 `TickRange` view drives physics/inner loop (`400 Hz`), estimation (`100 Hz`), and guidance/outer loop (`50 Hz`) without timing drift, backed by `std::expected<T, PipelineError>`.

7. **Cross-Platform Hardened CMake, Sanitizers & Fuzzing ([`snippets/CMakeLists.txt`](snippets/CMakeLists.txt))**
   - Enforces `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion` (plus `/bigobj` / `-Wa,-mbig-obj`), auto-discovers MuJoCo across Linux and Windows, provides `ASAN_UBSAN` / `TSAN` / `libFuzzer` presets (`config_parser_fuzzer`), and backs parallel `std::jthread` Monte-Carlo execution with TSan validation.

For module architecture and memory discipline details, see [`docs/architecture.md`](docs/architecture.md).

---

*Note: This repository is a concise engineering showcase of curated excerpts, architecture notes, and visual telemetry from the full autonomous interceptor stack.*
