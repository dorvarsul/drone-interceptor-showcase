# Architecture Overview — Deterministic C++23 GNC Stack

The **C++23** stack is the default closed-loop engine: it connects high-rate MuJoCo rigid-body dynamics to multi-rate estimation, optimal guidance, and dual-loop flight control without runtime garbage collection, dynamic allocations on the 400 Hz control thread, or opaque abstractions.

---

## 1. Closed-Loop Dataflow & Strict Module Boundaries

Every data transfer between pipeline stages uses immutable value types guarded by `std::expected<T, common::PipelineError>`. **No downstream module may reach around its input** to read MuJoCo ground truth or raw sensor packets.

```text
[1 Simulation] ──std::optional<RawSensorMeasurement> (noisy, delayed, dropout/clutter/FoV)──►
[2 Estimation] ──TargetStateEstimate (3-model IMM CV+CA+Singer, ownship-isolated)──►
[3 Guidance]   ──AccelerationCommand (limit-aware & lag-aware OGL + ZEM)──►
[4 Limiter]    ──LimitedAccelerationCommand (only saturation guard; honest KPI)──►
[5a Outer ctl] ──AttitudeReference (differential flatness roll/pitch/yaw + thrust)──►
[5b Inner ctl] ──BodyTorqueThrustCommand (400 Hz PD + angular-accel clamp)──►
[6 Mixer]      ──MotorCommand (4 × rotor RPM)──► back into [1 MujocoPlant]
```

### Multi-Rate Determinism (`pipeline/scheduler.hpp`)
To prevent timing drift and aliasing across heterogeneous sensors and actuators, all loops run off an integer step counter (`400 Hz` base tick `dt = 0.0025 s`):
- **400 Hz** (`period = 1`): MuJoCo step + inner attitude/rate PD + motor mixer
- **100 Hz** (`period = 4`): Degraded sensor frame acquisition & 3-model IMM / EKF update
- **50 Hz** (`period = 8`): Limit-aware OGL guidance + outer differential-flatness control

The scheduler uses a lazy C++23 `std::ranges::view_interface` (`TickRange`), yielding zero heap allocations over arbitrary flight durations.

---

## 2. Estimation & Limit-Aware Guidance

- **3-Model IMM Estimator (`estimation/imm.hpp`):** Blends Constant Velocity (CV), Constant Acceleration (CA), and Singer correlated-maneuver filters over a shared spherical measurement model (`measurement_model.hpp`). Subtracts `MujocoPlant::ownship_accel_world_m_s2()` to isolate true target acceleration, validates initial/re-acquired tracks with a zero-allocation `2-of-3` M-of-N gate, applies a 3-DOF NIS clutter gate (`chi2 <= 25.0`), coasts predict-only on dropouts (`std::nullopt`), and is statistically calibrated via Monte-Carlo $\chi^2$ NEES and NIS consistency tests.
- **Limit-Aware Optimal Guidance Law (`guidance/ogl.hpp`):** Preserves the exact lag-aware $N'(t_{go}/T)$ Zero-Effort-Miss formulation (`target_accel_lead_gain = 0.60`, gated by estimator acceleration variance) while adding horizon expansion on slow-closing launches, soft-terminal LQ effort regularization (`effort_regularization_tau_s = 0.115 s`) inside the mechanical tilt-lag window, and an ownship altitude-floor arrest barrier (`min_altitude_agl_m = 0.30 m`). **Saturation is never hidden inside guidance** — `command_limiter` remains the single place command clamping and KPI saturation (`limiter ∪ mixer`) are measured.
- **Realistic Degraded Sensor (`simulation/noisy_sensor.hpp`):** Models finite update rate, fixed-buffer variable latency jitter (`8 ms`), body-frame azimuth/elevation FoV (`±60°` az, `±49°` el, `+20°` pitch) with `40 m` max-range gating, `8%` packet dropouts, and `3%` uniform clutter detections with an owned `std::optional<std::mt19937_64>` RNG stream.

---

## 3. Memory Discipline & Zero-Allocation Verification

Allocating heap memory (`malloc`/`new`) inside a 400 Hz flight loop introduces unbounded latency spikes. The runtime loop maintains **strict zero-allocation discipline**:
- Fixed-size Eigen stack matrices (`Eigen::Matrix<double, 9, 9>`, `Eigen::Vector3d`).
- Pre-allocated circular delay buffers in `NoisyDelayedSensorModel` and fixed stack log buffers in `RunMetricsTracker` / `RunLoggingSession`.
- RAII `MujocoPlant` holding `mjModel*` / `mjData*` allocated *once* before takeoff.

### Instrumented Verification ([`snippets/test_zero_alloc.cpp`](../snippets/test_zero_alloc.cpp))
Built into a dedicated unsanitized test target (`interceptor_zero_alloc_tests`) so global `operator new` hooks never collide with ASan/TSan interceptors. The test wraps the closed-loop 400 Hz `Orchestrator` run (with `gusty()` wind, `realistic_sensor_params()`, `ImmFilter`, and limit-aware `OGL`) inside both a global C++ `operator new` counter and MuJoCo's `mju_user_malloc` callback hook — asserting **0 C++ allocations and 0 MuJoCo allocations** from takeoff to intercept.

---

## 4. Cross-Platform Reproducibility & Parallel Scale

1. **Portable IEEE-754 PRNG Transforms ([`snippets/rng.hpp`](../snippets/rng.hpp), [`snippets/rng.cpp`](../snippets/rng.cpp)):** Standard `<random>` distributions (`std::normal_distribution`, `std::uniform_real_distribution`, `std::discrete_distribution`) are not standardized across `libstdc++`, `libc++`, and MSVC STL. All stochastic draws route through deterministic FNV-1a + SplitMix64 `std::mt19937_64` streams (`RngFactory::derive_stream`) combined with portable IEEE-754 `uniform_01`, stateless Box-Muller `normal01`, `bernoulli`, and `weighted_index`.
2. **Thread-Safe Worker Pool (`analysis/montecarlo.hpp`):** Scenarios are sampled sequentially first from `master_seed`, then dispatched across isolated `std::jthread` workers — each owning an independent `MujocoPlant` and per-trial RNG streams — guaranteeing identical results across `N = 1`, `4`, or `16` threads and verified race-free under ThreadSanitizer (`[tsan]`).
3. **In-Memory Analysis Mode (`--no-logs`):** Bypasses CSV/JSON serialization for pure in-RAM KPI extraction (`~2,502×` real-time on 1,000 trials in `1.50 s`, separating airborne vs. underground target geometries), validated against disk logs to `< 1e-7`.

---

## 5. Engineering Hardening & Sanitizers ([`snippets/CMakeLists.txt`](../snippets/CMakeLists.txt))

- **Zero-Warning Policy:** Compiles cleanly under `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion` (plus `/W4 /WX /bigobj` on MSVC and `-Wa,-mbig-obj` on MinGW-W64 Debug).
- **CI Matrix:** GitHub Actions verifies Linux GCC (Debug + Release + 1,000-trial MC + Python E2E), Linux Clang (`ASAN_UBSAN`, `TSAN`, `libFuzzer`), and Windows MinGW-W64 (Release + CTest + zero-alloc + stress/MC).
- **Fuzzed Config Parsers:** `config_parser_fuzzer` (`libFuzzer` + Catch2 corpus regression test `test_config_fuzz_regression`) hammers `merge_params_yaml` and `scenario_from_yaml` against malformed YAML inputs.
