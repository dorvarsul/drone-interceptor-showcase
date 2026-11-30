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

> *3D MuJoCo simulation synchronized with IMM target estimation, limit-aware OGL commands, and actuator saturation telemetry.*

---

## Key Verified Metrics (`--trials 1000 --seed 0`)

| Metric | Target | Measured Result |
| :--- | :--- | :--- |
| **Monte-Carlo Throughput** | Real-time capable | **2,502× real-time** (1,000 flights / **1.50 s** wall, **1.50 ms/trial**) |
| **Mission Success Rate** | ≥ 90.0% | **93.1%** (`931/1,000` overall; **99.1%** / `908/916` airborne; `139/139` airborne `varying_speed`) |
| **Command Saturation Compliance** | ≤ 5% flight time | **95.7%** (up from 77% legacy; median **0.0%**) |
| **Median Hit Miss Distance** | ≤ 1.05 m | **0.006 m** (6 mm median hit across 1,000 trials) |
| **Max Airborne Target Speed** | ≥ 83.6 km/h | **83.9 km/h** (`varying_speed_crossing_84kmh`; **0.012 m** miss, **0.0%** sat) |
| **Realistic Degraded Sensing** | Dropouts + Clutter + FoV + Jitter | **93/100 (93.0%)** intercepted with M-of-N track confirmation & zero divergences |
| **400 Hz Loop Tick Latency** | < 2,500 µs budget | **4.50 µs median** (`5.74 µs` mean, `10.40 µs` p99 on desktop CPU) |
| **Hot-Loop Heap Allocations** | Strictly 0 | **0 C++ (`new`) and 0 MuJoCo (`mju_user_malloc`) allocations** |
| **Unit & Integration Tests** | 100% deterministic | **122/122** Catch2/CTest cases (Debug & Release, NEES/NIS, M-of-N, TSan, fuzz regression) |

---

## Engineering Highlights & Code Excerpts

Key source excerpts are included under [`snippets/`](snippets/) to illustrate the C++23 engineering patterns powering the full engine:

1. **Zero-Allocation Hot Loop Verification ([`snippets/test_zero_alloc.cpp`](snippets/test_zero_alloc.cpp))**
   - Intercepts global C++ `operator new` / `delete` and MuJoCo's `mju_user_malloc` in a dedicated unsanitized test target (`interceptor_zero_alloc_tests`) around a 400 Hz closed-loop run with `ImmFilter`, limit-aware `OGL`, `realistic_sensor_params()`, and `gusty()` wind — proving strictly zero heap allocations from takeoff to intercept.

2. **Cross-Platform IEEE-754 PRNG ([`snippets/rng.hpp`](snippets/rng.hpp), [`snippets/rng.cpp`](snippets/rng.cpp))**
   - Replaces implementation-defined `<random>` distributions with portable IEEE-754 `uniform_01`, stateless Box-Muller `normal01`, `bernoulli`, and `weighted_index` layered on deterministic `FNV-1a + SplitMix64 + std::mt19937_64` streams (`RngFactory::derive_stream`).

3. **Limit-Aware OGL + 3-Model IMM with M-of-N Track Confirmation (`guidance/ogl.hpp`, `estimation/imm.hpp`)**
   - Blends CV, CA, and Singer target models with ownship inertial acceleration isolation (`ownship_accel_world_m_s2()`), fixed-buffer M-of-N track confirmation (`2-of-3` + sustained-gate re-acquisition), 3-DOF NIS clutter gating (`chi2 <= 25.0`), dropout coasting, and Monte-Carlo $\chi^2$ NEES/NIS statistical consistency tests.
   - Couples IMM target-acceleration lead (`target_accel_lead_gain = 0.60`) with slow-closing horizon expansion, soft-terminal LQ effort regularization (`effort_regularization_tau_s = 0.115 s`), and a soft ownship altitude-floor guard (`min_altitude_agl_m = 0.30 m`) without masking saturation from `AccelerationCommandLimiter`.

4. **Realistic Degraded Sensor Simulation (`simulation/noisy_sensor.hpp`)**
   - Supports finite update rates, zero-allocation circular-buffer latency jitter, body-frame azimuth/elevation FoV gating with camera mount pitch, max-range cutoff, packet dropouts, and uniform clutter detections.

5. **Zero-Drift Multi-Rate Scheduler & Fail-Loud Contracts ([`snippets/scheduler.hpp`](snippets/scheduler.hpp), [`snippets/guards.hpp`](snippets/guards.hpp))**
   - Integer-period C++23 `TickRange` view drives physics/inner loop (`400 Hz`), estimation (`100 Hz`), and guidance/outer loop (`50 Hz`) without timing drift, backed by `std::expected<T, PipelineError>`.

6. **Cross-Platform Hardened CMake, Sanitizers & Fuzzing ([`snippets/CMakeLists.txt`](snippets/CMakeLists.txt))**
   - Enforces `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion` (plus `/bigobj` / `-Wa,-mbig-obj`), auto-discovers MuJoCo across Linux and Windows, provides `ASAN_UBSAN` / `TSAN` / `libFuzzer` presets (`config_parser_fuzzer`), and backs parallel `std::jthread` Monte-Carlo execution with TSan validation.

For module architecture and memory discipline details, see [`docs/architecture.md`](docs/architecture.md).

---

*Note: This repository is a concise engineering showcase of curated excerpts, architecture notes, and visual telemetry from the full autonomous interceptor stack.*
