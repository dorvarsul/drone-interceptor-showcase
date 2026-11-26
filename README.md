# Autonomous 6-DOF Quadrotor Simulation Stack (Python + C++23)

A deterministic 3D physics simulation of a 1 kg quadrotor autonomously tracking and converging onto a moving aerial target despite noisy, delayed sensors, gusty wind, and real motor limits. Built first as a Python/`MuJoCo` reference prototype and ported to a zero-heap-allocation **C++23** engine (**367.7x RTF** single-threaded; **2,515.9x RTF** across 16 threads) verified to near-machine precision against the Python oracle.

> **Source Code Access:** Core tracking/estimation/control math and tuned parameters are kept in a private repository due to dual-use considerations. Representative, non-sensitive C++23 infrastructure modules, build setup, and memory-verification tests are published directly in [`snippets/`](snippets/) and [`docs/architecture.md`](docs/architecture.md). For engineering reviews or technical interviews: **dvarsul@gmail.com**

<!-- Synced 3D MuJoCo Playbacks + Sanitized Telemetry -->
<p align="center">
  <img src="docs/media/sim_telemetry_sync.gif" alt="Synced 3D MuJoCo simulation and normalized tracking telemetry — sinusoidal weave under gusty wind" width="840"/>
</p>
<p align="center">
  <em><strong>Case 1 — Weaving Target + Gusty Wind (<code>trial_0059</code>):</strong> Quadrotor (cyan) tracks and meets a 3D sinusoidal target (orange) under gusty wind, with normalized range closing cleanly to zero (<code>True R/R0</code> vs. <code>EKF R_hat/R0</code>), zero altitude overshoot (<code>Z/Zmax</code>), and bounded motor effort (<code>M1–M4</code>).</em>
</p>

<p align="center">
  <img src="docs/media/sim_telemetry_sync_ramp.gif" alt="Synced 3D MuJoCo simulation and normalized tracking telemetry — accelerated speed-ramp crossing" width="840"/>
</p>
<p align="center">
  <em><strong>Case 2 — High-Speed Accelerating Target (<code>trial_0403</code>, 0.44x slow motion):</strong> Starting from hover, the quadrotor pitches to lead and converge onto an accelerating crossing target with zero altitude overshoot.</em>
</p>

---

## System Architecture

Six strictly isolated stages wired inside a deterministic multi-rate closed loop (`400 Hz` physics/inner attitude, `100 Hz` sensor/estimator, `50 Hz` guidance/outer control). Each arrow enforces a typed, immutable message contract—no stage can reach around its predecessor to inspect raw sensor packets or simulator ground truth:

```mermaid
flowchart LR
    Sim["1. Simulation Plant<br/>(MuJoCo 6-DOF RK4 @ 400 Hz)"]
    Est["2. State Estimator<br/>(Relative EKF @ 100 Hz)"]
    Guid["3. Guidance<br/>(Predictive Lead @ 50 Hz)"]
    Lim["4. Command Limiter<br/>(Tilt & Accel Bounds @ 50 Hz)"]
    Outer["5a. Outer Control<br/>(Accel -> Attitude @ 50 Hz)"]
    Inner["5b. Inner Control<br/>(Attitude PD @ 400 Hz)"]
    Mix["6. Motor Mixer<br/>(4-Rotor Allocation @ 400 Hz)"]

    Sim -->|"RawSensorMeasurement (100 Hz)"| Est
    Est -->|"TargetStateEstimate (50 Hz)"| Guid
    Guid -->|"AccelerationCommand (50 Hz)"| Lim
    Lim -->|"LimitedAccelerationCommand (50 Hz)"| Outer
    Outer -->|"AttitudeReference (50 Hz)"| Inner
    Sim -->|"Body Gyro Rates (400 Hz)"| Inner
    Inner -->|"BodyTorqueThrustCommand (400 Hz)"| Mix
    Mix -->|"MotorCommand (4x RPM, 400 Hz)"| Sim
```

For full module descriptions, coordinate conventions, and error-handling contracts, see [`docs/architecture.md`](docs/architecture.md).

---

## Benchmarks & Verification

**Test Environment:** `Intel Core i5-12600KF (10C / 16T)` · `32 GB RAM` · `Windows 11 Pro` · `MinGW-W64 g++ 15.2.0 (-O3, -std=c++23)` · `MuJoCo 3.10.0` · `Python 3.13.12`.

### Performance (Apples-to-Apples)

| Benchmark | Workload | C++23 `Release` | Python `3.13` Reference | Speedup / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **Single-Thread Compute** *(headless, no disk I/O)* | 11 baseline scenarios (`56.99 s` / `22,798` steps C++; `52.71 s` / `21,084` steps Py) | **`0.155 s`** (**`367.7x` RTF**)<br/>`6.80 µs/step` end-to-end | `4.368 s` (`12.1x` RTF)<br/>`207.2 µs/step` | **`30.5x` faster per step** |
| **Per-Step 400 Hz Tick Latency** *(no disk I/O)* | `22,798` closed-loop ticks (physics + EKF + guidance + control) | **`5.78 µs`** mean · **`4.90 µs`** p50<br/>**`8.40 µs`** p95 · **`12.10 µs`** p99 | — | `< 0.5%` of `2,500 µs` (`400 Hz`) real-time budget at p99 |
| **Parallel Scaling** *(headless, no disk I/O)* | 500 Monte Carlo trials (`46.3 min` / `1,111,821` steps) | 1T: `8.48 s` (**`327.8x` RTF**, `17.0 ms/trial`)<br/>16T (`std::jthread`): **`1.10 s`** (**`2,515.9x` RTF**, `2.21 ms/trial`) | — | **`7.68x` multi-core speedup** across 10C/16T |
| **End-to-End With Disk Logs** *(CSV + JSON + KPI read-back)* | 11 scenarios (`run_scenarios`)<br/>100 Monte Carlo trials (`seed=0`) | 1T: `0.523 s` (`109.0x` RTF)<br/>1T: `4.262 s` (`118.0x` RTF, `42.6 ms/trial`) | 1T: `6.606 s`<br/>1T: `53.046 s` (`530.5 ms/trial`) | **`12.6x`** (11 scen.) / **`12.4x`** (100 trials) |
| **400 Hz Memory Allocation Proof** | Closed-loop run under custom global `operator new` + MuJoCo `mju_user_malloc` hooks | **`0` C++ heap allocations**<br/>**`0` MuJoCo `mju_malloc` calls** | — | Verified in [`snippets/test_zero_alloc.cpp`](snippets/test_zero_alloc.cpp) |
| **Build & Test Suites** | Headless unit, MuJoCo physics, & golden-oracle parity tests | **105** C++23 (`Catch2`/`CTest`)<br/>Zero warnings (`-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion`) | **204** Python (`pytest`) | `< 1e-12` plant/control parity; `< 1e-11` EKF; `< 1e-10` zero-noise closed-loop |

> *Benchmark notes:*
> - **Why step counts differ (`22,798` vs. `21,084`):** Both engines run identical closest-approach early termination, but C++ draws sensor noise from `std::mt19937_64` while NumPy draws from `PCG64`, shifting the terminal capture step (hence normalizing by `µs/step` and `RTF`). With sensor noise disabled, both stacks execute an identical **`47,241` steps**; bitwise determinism holds within each engine across runs and thread counts.
> - **Why disk I/O is benchmarked separately:** Writing and re-parsing 500 per-trial CSV/JSON logs takes `76.4 s` across 16 threads due to filesystem I/O contention—69x slower than the `1.10 s` simulation engine itself. Note also that ASan/UBSan require Linux GCC/Clang or MSVC and are not bundled with MinGW-W64 on Windows; memory safety in the hot loop is verified via explicit allocation-hook tests and strict compiler warning gates.

### 500-Trial Monte Carlo KPIs (`seed=0`, C++23 `Release`)

- **Convergence Rate:** **`92.8%`** (`464/500`) — Linear `144/144` (`100%`), Static `104/105` (`99.0%`), Sinusoidal `134/137` (`97.8%`), Accel. Ramp `82/114` (`71.9%`).
- **Wind Robustness:** **`93.6%`** (`191/204`) under disturbed wind (`Moderate` `118/126`, `Gusty` `73/78`) vs `92.2%` (`273/296`) in calm air.
- **Accuracy & Limits:** Baseline suite **`11/11`** (`100%`); median normalized terminal residual **`0.0254`**; **`0.122 m`** overall EKF RMS range error; **`1.41%`** median actuator saturation duty (`73.4%` within budget).

<p align="center">
  <img src="docs/media/mc_distributions.png" alt="500-trial Monte Carlo normalized convergence, trajectory/wind breakdown, actuator duty, and speed scaling distributions" width="840"/>
</p>

<p align="center">
  <img src="docs/media/trajectory_tracking_trace.png" alt="Closed-loop dynamic tracking trace on a sinusoidal weave under gusty wind" width="840"/>
</p>

---

## Key Engineering Decisions

1. **Compile-Time `concepts` Wiring vs. Virtual Dispatch:** Stages bind statically through C++20 `concepts` (`PipelineComponents`), letting tests inject mocks or alternative modules while keeping zero vtable overhead in the `400 Hz` loop.
2. **Decoupled Multi-Rate Clock (`TickRange`):** `50 Hz` planning/guidance and `400 Hz` attitude stabilization run on exact integer divisors of `SIM_HZ` (`static_assert`-checked), avoiding floating-point timing drift without collapsing loop rates.
3. **Empirically Verified Zero-Allocation Loop:** Fixed-size `Eigen` matrices, a preallocated circular sensor delay buffer, lazy `std::ranges::view_interface` ticks, and `std::expected` error handling keep the closed-loop simulation at **0 heap allocations** (tested, not assumed).
4. **Bitwise Determinism Across Threads:** `RngFactory` derives call-order-independent streams (`constexpr` FNV-1a + SplitMix64 + `std::mt19937_64`), and parallel Monte Carlo batches pre-sample all trial specs sequentially before `std::jthread` execution so results are byte-identical across worker counts.

---

## Representative C++23 Code Snippets

Example from [`snippets/scheduler.hpp`](snippets/scheduler.hpp) — lazy, zero-allocation `std::ranges::view_interface` driving the integer-period multi-rate loop:

```cpp
class TickRange : public std::ranges::view_interface<TickRange> {
public:
    struct Sentinel {};
    class Iterator {
        // ...
        [[nodiscard]] Tick operator*() const noexcept {
            return Tick{
                .step_index = step_,
                .sim_time_s = static_cast<double>(step_) / static_cast<double>(sim_hz_),
                .run_inner_loop = (step_ % inner_period_) == 0,
                .run_outer_loop = (step_ % outer_period_) == 0,
                .run_estimation = (step_ % estimation_period_) == 0,
                .run_guidance = (step_ % guidance_period_) == 0,
            };
        }
        [[nodiscard]] bool operator==(Sentinel) const noexcept { return step_ >= num_steps_; }
    };
    [[nodiscard]] Iterator begin() const noexcept;
    [[nodiscard]] Sentinel end() const noexcept { return {}; }
};
```

| File | What It Demonstrates |
| :--- | :--- |
| [`snippets/CMakeLists.txt`](snippets/CMakeLists.txt) | C++23 build config, strict `-Werror` flags, `FetchContent`, Catch2 + CTest discovery |
| [`snippets/scheduler.hpp`](snippets/scheduler.hpp) / [`.cpp`](snippets/scheduler.cpp) | `std::ranges::view_interface` lazy tick range + integer-period validation |
| [`snippets/rng.hpp`](snippets/rng.hpp) / [`.cpp`](snippets/rng.cpp) | `constexpr` FNV-1a + SplitMix64 call-order-independent `RngFactory` |
| [`snippets/guards.hpp`](snippets/guards.hpp) | `std::expected<T, PipelineError>` fail-loud finiteness & range contracts |
| [`snippets/test_zero_alloc.cpp`](snippets/test_zero_alloc.cpp) | Catch2 test overriding global `operator new` & MuJoCo `mju_user_malloc` to assert 0 allocations |
