# Software Architecture & C++23 Implementation Notes

This document breaks down the six-stage closed-loop architecture, data contracts, and C++23 systems patterns used in the simulation engine.

---

## 1. Six-Stage Isolated Pipeline

Every module communicates strictly through typed, immutable messages (`common/types.hpp`). No downstream stage can bypass its predecessor to read raw sensor readings or simulator ground truth.

```mermaid
flowchart LR
    Sim["1. Simulation Plant<br/>(MuJoCo 6-DOF RK4 @ 400 Hz)"]
    Est["2. State Estimator<br/>(Relative Filter @ 100 Hz)"]
    Guid["3. Guidance<br/>(Lead Pursuit @ 50 Hz)"]
    Lim["4. Command Limiter<br/>(Accel & Tilt Bounds @ 50 Hz)"]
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

---

## 2. Module Breakdown

### Simulation & Environment (`simulation/`)
- **`MujocoPlant` (`mujoco_plant`):** Move-only RAII wrapper around MuJoCo `3.10.0` (`mjModel*` and `mjData*` managed via `std::unique_ptr` custom deleters). Validates XML timestep and airframe mass on load against compile-time `constants.hpp` values, and uses zero-copy `Eigen::Map` views into MuJoCo state arrays.
- **`TargetTrajectory` (`trajectories`):** Closed-form deterministic target motion models (`Static`, `Linear`, `Sinusoidal`, `VaryingSpeed`) stored in a value-semantic `std::variant` and dispatched via `std::visit`.
- **`WindField` (`wind`):** Combines steady wind with a precomputed, seeded 3-axis gust table sampled by linear interpolation during simulation steps.
- **`NoisyDelayedSensorModel` (`noisy_sensor`):** Simulates a `100 Hz` range-and-angle tracker with seeded Gaussian noise, bias, optional quantization, finite sample-and-hold cadence, and a **preallocated circular ring buffer** for measurement latency (`0` heap allocations during `measure()`).
- **`RotorActuatorModel` (`actuators`):** Maps 4 rotor speeds (`[front, right, back, left]`) to body thrust and reaction torques with quadratic scaling and `[0, RPM_max]` clamping.

### State Estimation, Guidance & Control (`estimation/`, `guidance/`, `control/`)
- **State Estimator (`ekf`, `100 Hz`):** Tracks 9 relative states (position, velocity, acceleration) from noisy spherical sensor packets, compensates for measurement latency up to `t_now`, and fails loudly if state becomes non-finite or covariance exceeds divergence bounds.
- **Guidance (`ogl` / `time_to_go` / `zem`, `50 Hz`):** Predictive lead guidance computing an ideal 3D acceleration command to drive predicted future miss distance toward zero while damping vertical overshoot.
- **Command Limiter (`command_limiter`, `50 Hz`):** Single owner of safety limits on tilt angle and acceleration magnitude; logs exact saturation flags and clipped magnitudes.
- **Dual-Rate Flight Control (`outer_loop` @ `50 Hz`, `inner_loop` @ `400 Hz`):** Outer loop maps limited 3D acceleration into roll, pitch, yaw, and collective thrust targets; inner loop tracks attitude targets at `400 Hz` using body gyro rates and quaternion representations.
- **Motor Mixer (`motor_mixer`, `400 Hz`):** Solves the 4-rotor thrust/torque allocation, prioritizes roll/pitch attitude stability over collective throttle on low-thrust turns, clamps to physical RPM bounds, and reports mixer saturation.

---

## 3. Core C++23 Engineering Patterns

1. **Compile-Time Wiring (`C++20 concepts`):**
   `PipelineComponents` constrains every stage via concepts (`SensorModel`, `Estimator`, `GuidanceLaw`, `CommandLimiter`, `OuterLoopController`, `InnerLoopController`, `MotorMixer`, `Plant`, `Renderer`) and verifies satisfaction with `static_assert`. Stage implementations swap cleanly in tests with zero virtual-dispatch overhead.
2. **Explicit Error Handling (`std::expected`):**
   Every boundary constructor and tick step returns `std::expected<T, PipelineError>`. Numerical issues (`NaN`/`Inf`), contract violations, and invalid YAML configs halt execution immediately instead of silently propagating. See [`snippets/guards.hpp`](../snippets/guards.hpp).
3. **Zero-Heap-Allocation 400 Hz Loop:**
   Fixed-size `Eigen` stack vectors/matrices, a preallocated sensor delay ring buffer, and `TickRange` (`std::ranges::view_interface`, [`snippets/scheduler.hpp`](../snippets/scheduler.hpp)) keep the hot simulation loop allocation-free. Verified empirically in [`snippets/test_zero_alloc.cpp`](../snippets/test_zero_alloc.cpp) using global `operator new` and MuJoCo `mju_user_malloc` hooks (`0` allocations).
4. **Bitwise Determinism Across Thread Counts:**
   - **Integer-period multi-rate clock:** `SIM_HZ % rate_hz == 0` enforced at compile time (`static_assert`) and runtime (`MultiRateScheduler::create`).
   - **Call-order-independent RNG:** `RngFactory` derives independent `std::mt19937_64` streams per subsystem (`"sensor"`, `"wind"`) using `constexpr` FNV-1a + SplitMix64 hashing ([`snippets/rng.hpp`](../snippets/rng.hpp)).
   - **Deterministic `std::jthread` Monte Carlo:** All trial configurations are sampled sequentially from `master_seed` before dispatching to worker threads, guaranteeing byte-identical results regardless of worker count.
5. **Cross-Language Golden-Oracle Verification:**
   Shared XML models and YAML scenarios drive both the Python reference stack and the C++23 engine. Catch2 integration tests verify numerical parity (`< 1e-12` on coordinate frames, control stages, and 400-step MuJoCo physics; `< 1e-11` on 500-step EKF streams).

---

## 4. Coordinate Frames & Multi-Rate Timing

| Concept | Definition | Enforcement |
| :--- | :--- | :--- |
| **World Frame (`W`)** | Right-handed **Z-up** (`+X` forward, `+Y` left, `+Z` altitude) | Shared `frames` geometry module |
| **Body Frame (`B`)** | Right-handed **FLU** (`+X` forward, `+Y` left, `+Z` up) | Quaternions (`[w, x, y, z]`) internally |
| **Multi-Rate Clock** | Physics & inner loop `400 Hz` (`2.5 ms`); sensor & estimator `100 Hz` (`10 ms`); guidance & outer loop `50 Hz` (`20 ms`) | Integer periods via `TickRange` + `static_assert` |
