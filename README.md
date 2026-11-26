# Autonomous 6-DOF Quadrotor GNC & Real-Time Simulation Stack

## Source Code Access

Due to dual-use considerations surrounding autonomous high-speed target tracking and terminal guidance, the core source code, tuned controller/estimator parameters, and scenario files are kept in a private repository.

For engineering reviews, technical interviews, or research collaboration
email: **dvarsul@gmail.com**

## Intro

A deterministic 3D physics simulation of a 1 kg quadrotor drone autonomously tracking and converging onto a moving aerial target despite noisy, delayed sensors, gusty wind, and real motor limits. Built first as an exact-math Python/MuJoCo reference prototype and ported to a zero-heap-allocation **C++23** engine (`~71x` faster than real time across 500 randomized 3D flights) verified to near-machine precision against the Python oracle.

> **Quick Glossary for Non-GNC Readers:**
> - **GNC (Guidance, Navigation, and Control):** The classical robotics loop that decides *where to steer* (Guidance), estimates *where things are* from imperfect sensors (Navigation/Estimation), and *spins the motors* to stabilize and move the craft (Control).
> - **6-DOF (Six Degrees of Freedom):** Full 3D motion—moving forward/left/up (`X, Y, Z`) and rotating freely (`roll, pitch, yaw`).
> - **Monte Carlo Testing:** Running hundreds of randomized simulations (varying geometries, speeds, and wind) rather than tuning for one lucky test case.
> - **RTF (Real-Time Factor):** How fast the simulation runs compared to wall-clock time (`71.2x` RTF means `46 minutes` of simulated flight ran in `39 seconds`).

<!-- Synced 3D MuJoCo Playbacks + Sanitized Telemetry -->
<p align="center">
  <img src="docs/media/sim_telemetry_sync.gif" alt="Synced 3D MuJoCo simulation and normalized tracking telemetry — sinusoidal weave under gusty wind" width="840"/>
</p>
<p align="center">
  <em><strong>Case 1 — Weaving Target + Gusty Wind (<code>trial_0059</code>):</strong> The autonomous quadrotor (cyan trail) tracks and meets a moving target flying a 3D sinusoidal S-curve (orange trail) in gusty wind. On the right: normalized distance shrinking to zero (<code>True R/R0</code> vs. smoothed Kalman filter estimate <code>EKF R_hat/R0</code>), smooth altitude climb with no overshoot (<code>Z/Zmax</code>), and individual motor effort across all 4 propellers (<code>M1–M4</code>).</em>
</p>

<p align="center">
  <img src="docs/media/sim_telemetry_sync_ramp.gif" alt="Synced 3D MuJoCo simulation and normalized tracking telemetry — accelerated speed-ramp crossing" width="840"/>
</p>
<p align="center">
  <em><strong>Case 2 — High-Speed Accelerating Target (<code>trial_0403</code>, 0.44x slow motion):</strong> Starting from a hover, the quadrotor (cyan trail) pitches hard to lead and converge onto an accelerating crossing target (orange trail), reaching it smoothly with zero altitude overshoot.</em>
</p>

---

## System Architecture & Pipeline Contract

Rather than training an opaque end-to-end neural network, the stack uses a **Classical Hierarchical Architecture** made of 6 strictly isolated stages inside a closed loop. Every arrow below enforces a typed, immutable message contract—no module is allowed to bypass its predecessor to peek at raw sensor packets or simulator ground truth:

```mermaid
flowchart LR
    Sim["1. Simulation Plant<br/>(MuJoCo 6-DOF RK4 @ 400 Hz)<br/>+ Wind + Noisy Sensor"]
    Est["2. State Estimator<br/>(9-State Relative EKF<br/>@ 100 Hz)"]
    Guid["3. Guidance Law<br/>(Optimal Guidance Law / OGL<br/>@ 50 Hz)"]
    Lim["4. Command Limiter<br/>(Tilt & Accel Bounds<br/>@ 50 Hz)"]
    Outer["5a. Outer Control<br/>(Differential Flatness<br/>@ 50 Hz)"]
    Inner["5b. Inner Control<br/>(Strapdown Attitude PD<br/>@ 400 Hz)"]
    Mix["6. Motor Mixer<br/>(Quadratic '+' Allocation<br/>@ 400 Hz)"]

    Sim -->|"RawSensorMeasurement<br/>Spherical LOS + Latency @ 100 Hz"| Est
    Est -->|"TargetStateEstimate<br/>World (Z-up) + 9x9 Cov @ 50 Hz"| Guid
    Guid -->|"AccelerationCommand<br/>Ideal World Accel @ 50 Hz"| Lim
    Lim -->|"LimitedAccelerationCommand<br/>Safe Accel + Sat. Flag @ 50 Hz"| Outer
    Outer -->|"AttitudeReference<br/>Roll/Pitch/Yaw + Thrust @ 50 Hz"| Inner
    Sim -->|"Body Angular Rates (Gyro)<br/>Body FLU @ 400 Hz"| Inner
    Inner -->|"BodyTorqueThrustCommand<br/>Body FLU @ 400 Hz"| Mix
    Mix -->|"MotorCommand (4x RPM)<br/>Clamped [0, Max] @ 400 Hz"| Sim
```

### Coordinate Frames & Multi-Rate Timing

| Concept | Definition | Why & How Enforced |
| :--- | :--- | :--- |
| **World Frame (`W`)** | Right-handed **Z-up** (`+X` forward reference, `+Y` left, `+Z` altitude) | Fixed inertial ground coordinates; `+Z` altitude gets dedicated overshoot protection |
| **Body Frame (`B`)** | Right-handed **FLU** (`+X` forward, `+Y` left, `+Z` up—rotates with drone) | Rotations stored as **Hamilton quaternions** `[w, x, y, z]` (no gimbal lock), converted to `Z-Y-X` Euler angles for tilt targets |
| **LOS Angles** | Azimuth (`-pi` to `pi` in `X-Y` plane) and Elevation (`-pi/2` to `pi/2` above `X-Y`) | Shared geometry helper (`frames`) ensures sensors, EKF, and guidance agree on sign rules |
| **Multi-Rate Clock** | Physics & inner loop **400 Hz** (`2.5 ms`); sensor & EKF **100 Hz** (`10 ms`); guidance & outer loop **50 Hz** (`20 ms`) | Integer step periods (`SIM_HZ % rate_hz == 0` enforced via C++ `static_assert`) eliminate floating-point timing drift |

---

## Visual Intuition: How the Math Works Together

<p align="center">
  <img src="docs/media/gnc_concepts_visual.png" alt="Visual explanation of ZEM predictive lead pursuit, quadrotor tilt physics with thrust projection, and EKF latency compensation" width="880"/>
</p>
<p align="center">
  <em><strong>Visual Guide to the Core GNC Mechanics:</strong> (A) Aiming ahead of a moving target instead of chasing its tail. (B) How tilting redirects rotor lift sideways, and why thrust projection stops accidental climbing. (C) How the EKF cancels sensor delay across the multi-rate clock.</em>
</p>

---

## Deep Dive: All Project Modules Explained

### 1. Simulation & Environment (`simulation/`)
Everything that represents the physical world—and only this layer—knows ground truth:

- **`MujocoPlant` (`mujoco_plant`):** Wraps the MuJoCo `3.10.0` physics engine (`400 Hz` fixed-step **RK4** solver) around a `1.0 kg` "+"-configuration quadcopter (`0.15 m` arm length, diagonal inertia tensor). On load, it fails loudly if the XML timestep or body mass disagrees with code constants. In C++23, `mjModel*` and `mjData*` are wrapped in a move-only RAII class (`std::unique_ptr` custom deleters) using zero-copy `Eigen::Map` views.
- **`TargetTrajectory` (`trajectories`):** Models the moving reference target as a contact-disabled MuJoCo `mocap` body following closed-form deterministic paths (modeled in C++23 as a value-semantic `std::variant` dispatched with `std::visit`):
  - `StaticTrajectory`: fixed hover point.
  - `LinearTrajectory`: constant-velocity straight flight.
  - `SinusoidalTrajectory`: constant drift plus 3D sinusoidal weaving (exercises lateral tracking and altitude damping).
  - `VaryingSpeedTrajectory`: straight-line heading ramping linearly from an initial speed to a high peak speed.
- **`WindField` (`wind`):** Built-in MuJoCo air drag is turned off so wind is explicit and deterministic. Combines a steady wind vector with 3-axis **Ornstein-Uhlenbeck (Gauss-Markov) gusts**—temporally correlated turbulence that swells and decays smoothly rather than random frame-to-frame white noise. The entire gust series is precomputed once from a dedicated RNG stream and sampled via linear interpolation, applying linear aerodynamic drag proportional to air-relative velocity.
- **`NoisyDelayedSensorModel` (`sensors/noisy_sensor`):** Simulates a realistic `100 Hz` range-and-angle tracker (`range`, `los_azimuth`, `los_elevation`). Corrupts true geometry with seeded Gaussian noise, optional constant channel bias, optional quantization, finite sample-and-hold cadence, and a bounded `deque` delay buffer that stamps each emitted reading with its exact age (`latency_s`).
  - *Scope note:* Packet dropouts and a noisy MEMS IMU model are **not** simulated; inner-loop gyro feedback reads body rotation rates directly from MuJoCo's free-joint velocities (`qvel`).
- **`RotorActuatorModel` (`actuators`):** Converts four rotor speeds (`[front, right, back, left]`) into body `+Z` thrust and reaction torques using quadratic rotor scaling (`RPM^2`), clamping to physical `[0, RPM_max]` limits and emitting explicit saturation events.

---

### 2. State Estimation (`estimation/`): 9-State Extended Kalman Filter (`ekf`)
If you feed noisy, delayed sensor angles straight into a guidance law, the drone thrashes violently and misses fast turns. The **100 Hz Extended Kalman Filter** solves both noise and delay:

```mermaid
sequenceDiagram
    participant S as Target Sensor (100 Hz)
    participant E as 9-State EKF (100 Hz)
    participant G as Guidance / OGL (50 Hz)

    S->>E: RawSensorMeasurement (range, az, el, t_meas, latency)
    Note over E: 1. Predict filter state forward to t_meas<br/>(constant-accel random-walk kinematics)
    Note over E: 2. Update with wrapped angle innovations (-pi, pi],<br/>analytic 3x9 Jacobian, LDLT solve & Joseph-form cov
    Note over E: 3. Forward-predict state by latency_s to t_now
    E->>G: TargetStateEstimate (clean pos, vel, acc, LOS rate, cov, quality)
```

- **9-State Relative Kinematics:** Tracks `[relative_pos(3), relative_vel(3), relative_acc(3)]` in the world frame (`target - quadrotor`). Because the filter operates strictly on relative observations without receiving the drone's own acceleration commands, ego maneuvers are modeled honestly via velocity/acceleration process noise.
- **Nonlinear Spherical Measurement Model:** Maps predicted Cartesian relative position to spherical `(range, azimuth, elevation)` via an analytic `3×9` Jacobian (with a singularity guard when the target is directly overhead/below), wraps azimuth/elevation residuals to `(-pi, pi]`, solves the Kalman gain via `LDLT` factorization (C++23 fixed-size `Eigen` stack matrices), and updates covariance using the **Joseph form** to guarantee positive-definiteness against floating-point drift.
- **Latency Compensation & Divergence Guards:** Internal state stays synchronized to each measurement's generation timestamp (`t_meas`), then forward-predicts by `measurement.latency_s` when publishing `TargetStateEstimate` so Guidance sees *current* predicted state plus a `[0, 1]` quality confidence score. Any `NaN`/`Inf` or covariance trace blow-up triggers an immediate fail-loud error.

---

### 3. Guidance Law (`guidance/`): Optimal Guidance Law (`ogl`, `zem`, `time_to_go`)
The Guidance stage (`50 Hz`) decides *how the drone should accelerate* in 3D space. Three classical strategies were evaluated during design, with **Optimal Guidance Law (OGL)** chosen over standard Proportional Navigation (`PN`), Augmented PN (`APN`), and Deep Reinforcement Learning:

- **Why Classical OGL Instead of Deep RL or Simple Tail-Chasing?**
  - *vs. Tail-Chasing:* Pointing directly at where a moving target is *right now* forces a curved chase from behind that wastes energy and loses against fast crossing paths.
  - *vs. Deep RL:* Deep RL policies can exploit simulator quirks, overreact to sensor jitter, and lack mathematical explainability or bitwise determinism.
  - *vs. PN / APN:* Classical PN assumes the vehicle turns *instantaneously*. A quadrotor cannot—it has physical rotational inertia ("tilt lag") before thrust shifts sideways.
- **How OGL Works (`ogl` + `zem` + `time_to_go`):**
  1. **Zero-Effort-Miss (`ZEM`):** Computes the predicted miss vector—where the drone and target would pass each other if the drone stopped accelerating (`ZEM = r + v · t_go`). OGL commands acceleration proportional to `ZEM / t_go^2` to drive that predicted miss to zero (straightening the flight path into a constant-bearing lead trajectory).
  2. **Conditioned Time-to-Go (`time_to_go`):** Computes `t_go = range / closing_speed` while closing. When starting from a hover (`closing_speed ~ 0`) or receding, dividing by closing speed would blow up—so `time_to_go` cleanly substitutes a calibrated reference closing speed to synthesize a smooth launch command, clamped inside `[t_min, t_max]` to prevent terminal `1 / t_go^2` blow-ups.
  3. **Tilt-Lag-Aware Navigation Ratio ($N'$):** Uses the closed-form OGL schedule (`N'(t_go / T)`) derived from Linear-Quadratic optimal control (`min miss^2 + ∫ effort^2 dt`) for a first-order attitude lag `1 / (T·s + 1)`. Far from the target (`t_go >> T`), `N'` settles smoothly toward `3` (energy-optimal pursuit); as `t_go` shrinks near the end, `N'` rises within safe `[N_min, N_max]` bounds to preempt the airframe's physical turning delay.
  4. **Altitude Overshoot Penalty (`b`):** Vertical (`Z`) overshoot is costly for level convergence. OGL attenuates the vertical channel by `1 / (1 + b)`, trading a small bit of climb aggressiveness to suppress vertical overshooting.
  5. **Why Target-Acceleration Feedforward (`use_target_acceleration`) Is Gated Off:** Augmented ZEM adds `0.5 · a · t_go^2` to anticipate evasive turns. However, because the EKF estimates *relative* acceleration (`a_target - a_drone`), against steady targets `a_rel` mostly reflects the *drone's own acceleration*—so feeding it back creates positive feedback. The feature is implemented behind an explicit config switch (`False` by default) until absolute target acceleration isolation is added.

---

### 4. Flight Control & Actuation (`control/`)
Converts the ideal 3D world acceleration vector from Guidance into 4 real motor speeds across 4 cleanly separated sub-stages:

- **Stage 4 — Command Limiter (`command_limiter`, `50 Hz`):** The single owner of acceleration safety bounds. Clamps horizontal acceleration to the maximum allowable tilt angle (`g · tan(θ_max)`) and caps total acceleration magnitude, logging `saturated` + how much acceleration was removed.
- **Stage 5a — Outer Loop (`outer_loop`, `50 Hz`):** Uses **differential flatness**—zero PID tuning needed. Because a quadrotor's propellers only push along its body `+Z` axis, the required 3D force vector (`a_cmd + gravity`) mathematically determines exact target `roll`, `pitch`, and collective `thrust` in closed form (holding `yaw = 0`, since a quadrotor translates in any direction by rolling and pitching).
- **Stage 5b — Inner Loop (`inner_loop`, `400 Hz`):**
  - Reads *only* 3-axis body rotation rates (`body_rates_rad_s`, the gyro analogue) and integrates its own orientation estimate using the exact **quaternion exponential map** (no Euler gimbal lock).
  - Runs a 3-axis PD attitude controller (with gentle yaw gains since yaw comes from weak drag torque `kQ`, whereas roll/pitch use full arm levers `kT · arm`) and caps angular acceleration so big angle steps become smooth, rate-limited turns rather than impossible torque spikes.
  - **Geometric Thrust Projection:** Scales collective thrust by the non-negative alignment (`dot product`) between the *desired* thrust axis and the drone's *actual* current body `+Z` axis. Without this projection, high-thrust commands during the split-second while the drone is still pitching over push straight up and make the drone "balloon" above the target.
- **Stage 6 — Motor Mixer (`motor_mixer`, `400 Hz`):** Solves the `4×4` algebraic inverse of the `"+"`-configuration rotor model (`[front, right, back, left]`). Uses **attitude-priority collective boost**: if a requested torque drives one rotor's thrust negative (physically impossible), all four rotor thrusts are shifted upward by the same amount—keeping roll, pitch, and yaw torque differences exact—before checking hard upper RPM limits and flagging `mixer_saturated`.

---

### 5. Pipeline, Determinism, Analysis & C++23 Architecture (`pipeline/`, `common/`, `config/`, `analysis/`, `scripts/`, `cpp/`)

```mermaid
flowchart TB
    subgraph Shared["Shared Ground Truth Assets (Single Source of Truth)"]
        XML["models/*.xml<br/>(scene, quadcopter, target)"]
        YAML["scenarios/**/*.yaml<br/>(11 baseline, 11 stress, 2 ablation)"]
    end

    subgraph Python["Python Reference Stack (Golden Oracle)"]
        PyCore["src/ Python package<br/>numpy + mujoco + pyyaml"]
        PyTest["204 pytest Tests"]
        PyRep["scripts/replay.py<br/>& reporting.py (Agg plots)"]
    end

    subgraph Cpp["C++23 Real-Time Engine (Zero-Allocation 400 Hz Loop)"]
        CppCore["cpp/include & cpp/src<br/>Eigen 3 + MuJoCo C API + Concepts + std::expected"]
        CppTest["103 Catch2 / CTest Cases<br/>(-Wall -Wextra -Wpedantic -Werror)"]
        CppMC["run_montecarlo.exe<br/>(std::jthread parallel pool)"]
    end

    XML --> PyCore
    XML --> CppCore
    YAML --> PyCore
    YAML --> CppCore
    PyCore -. "Golden parity verified<br/>(< 1e-12 plant/ctrl, < 1e-11 EKF)" .-> CppTest
    CppMC -->|"21-col CSV + JSON snapshots"| PyRep
```

- **Multi-Rate Orchestration (`pipeline/`):**
  - `MultiRateScheduler` drives loops on exact integer multiples of the `400 Hz` physics clock (implemented in C++23 as a zero-allocation `TickRange` `std::ranges::view_interface`).
  - `Orchestrator` wires all components via dependency injection (`PipelineComponents` / C++20 `concepts`), enforces headless execution (`NullRenderer` guard), optionally stops cleanly at closest approach inside a terminal capture zone (avoiding meaningless post-pass flyby dilution of saturation metrics), and records deterministic 21-column `run_log.csv` + `run_config.json` snapshots.
- **Cross-Cutting Safety & Determinism (`common/`, `config/`):**
  - `types`: Immutable message contracts (`frozen` Python dataclasses with read-only arrays; private C++ classes with validated `create(...)` factories returning `std::expected`).
  - `guards`: Fail-loud checks for `NaN`/`Inf`, shape mismatches, out-of-range states, and EKF divergence.
  - `rng`: `RngFactory` derives independent named child streams (`"sensor"`, `"wind"`) using order-independent hashing (`SeedSequence` in Python; `constexpr` FNV-1a + SplitMix64 + `std::mt19937_64` in C++23). Identical `(seed, config)` produces **byte-identical logs**, even across multi-threaded worker counts.
  - `config`: Separates immutable physical constants (`constants`) from YAML-overridable tuning (`params`), rejecting unknown YAML keys or conflicting wind presets loudly.
- **KPI Analysis, Suites & Replay (`analysis/`, `scripts/`):**
  - `kpis`: Grades every run log on closest-approach residual, convergence time, altitude overshoot, peak speed, and honest dual-stage saturation (`limiter_saturated || mixer_saturated`).
  - `scenarios` & `montecarlo`: Runs 22 declarative YAML scenarios (11 baseline, 11 stress probes including 3D weaves and gusty wind) plus seeded `std::jthread` Monte Carlo batches writing `batch_kpis.csv` and `batch_manifest.json`.
  - `scripts/replay.py`: Opt-in offline 3D MuJoCo viewer (top-down isometric or body-tracking chase cam) that reads recorded CSV logs without touching live physics or simulation ground truth.

---

## Verification & Performance Benchmarks

Evaluated on a **500-trial randomized 3D Monte Carlo batch** (`seed=0`, `1,111,821` total simulation steps / `~46.3 minutes` of simulated flight) and the **11-scenario deterministic baseline suite** using the C++23 `Release` binaries. Sensitive operational capture bounds and raw target speeds are normalized or omitted.

| Metric | What It Measures | C++23 `Release` Result | Breakdown / Notes |
| :--- | :--- | :--- | :--- |
| **500-Trial Convergence Rate** | % of 500 randomized flights meeting terminal convergence | **92.8%** (`464/500`) | Linear `144/144` (100%), Static `104/105` (99.0%), Sinusoidal `134/137` (97.8%), Accel. Ramp `82/114` (71.9%) |
| **Wind Robustness** | Convergence across the 204 wind-disturbed random trials | **93.6%** (`191/204`) | Moderate `118/126` (93.7%), Gusty `73/78` (93.6%), Calm `273/296` (92.2%) |
| **Baseline Scenario Suite** | 11 fixed benchmark scenarios covering standard 3D geometries | **11/11** (`100%` pass) | Completed single-threaded in `0.972 s` |
| **Normalized Terminal Residual** | Closest approach divided by the acceptance threshold ($R_{\text{norm}}$) | **`0.0254`** median (`0.0313` all trials; `0.285` p90) | `95.8%` vertical-overshoot compliance (`0.0050` median normalized overshoot) |
| **EKF Range Error (RMS)** | Root-mean-square estimation error across all `1.11M` logged frames | **`0.122 m`** overall (`0.119 m` median trial RMS) | Confirms EKF attenuation of noisy, delayed spherical returns |
| **Actuator Saturation Duty** | % of flight time where commands or rotors hit physical limits | **`1.41%`** median | `73.4%` (`367/500`) within duty budget; tail occurs on short, high-rate turns |
| **Single-Thread Speed & RTF** | Wall time per `400 Hz` step & speedup vs. real time (11 scenarios, incl. CSV I/O) | **`42.7 µs/step`** mean<br/>**`58.6x` RTF** | `56.99 s` of simulated flight finished in `0.972 s` (`run_scenarios`) |
| **Parallel 500-Trial RTF** | Speedup across 500 `std::jthread` trials (`46.3 min` flight, incl. 500 CSV/JSON logs) | **`71.2x` RTF**<br/>(`~0.078 s/trial`, `39.06 s` total) | `~14x` faster per trial than the single-process Python prototype (`~1.1 s/trial`) |
| **Per-Step p99 Latency** | Worst-case 99th-percentile time for one `400 Hz` control tick (excl. disk I/O) | `[TBD - requires per-step timing instrumentation]` | Mean end-to-end step time *including* CSV logging is `42.7 µs` vs. a `2,500 µs` budget |
| **Automated Test Suites** | Headless unit + MuJoCo integration tests | **204** Python tests (`pytest`)<br/>**103** C++23 tests (`CTest`/`Catch2`) | Zero-warning C++23 build (`-Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion`) |

<p align="center">
  <img src="docs/media/mc_distributions.png" alt="500-trial Monte Carlo normalized convergence, trajectory/wind breakdown, actuator duty, and speed scaling distributions" width="840"/>
</p>
<p align="center">
  <em><strong>500-Trial Monte Carlo Summary (<code>seed=0</code>, C++23 <code>Release</code>):</strong> (Top-left) Most converged trials finish within 2.5% of the normalized envelope. (Top-right) Convergence holds above 93% even under moderate and gusty winds. (Bottom-left) Median actuator saturation is 1.41% of flight time. (Bottom-right) Normalized residual across normalized target speeds.</em>
</p>

<p align="center">
  <img src="docs/media/trajectory_tracking_trace.png" alt="Closed-loop dynamic tracking trace on a sinusoidal weave under gusty Ornstein-Uhlenbeck wind" width="840"/>
</p>
<p align="center">
  <em><strong>Single-Flight Diagnostic (<code>trial_0059</code>):</strong> Top-down flight path, smooth vertical convergence with zero altitude overshoot, and EKF range tracking converging cleanly to zero under gusty wind.</em>
</p>

---

## Key Engineering Decisions & Trade-offs

1. **Modular Classical Architecture vs. End-to-End AI / Reinforcement Learning**
   - *Choice:* Split GNC into 6 explicit mathematical stages wired via Python ABCs and **C++20 `concepts`**, rather than training a black-box neural network policy.
   - *Why & Trade-off:* Neural policies can exploit simulator quirks or twitch violently under sensor noise. Classical modular math takes more up-front modeling, but every failure mode can be debugged stage-by-stage, modules swap cleanly with zero virtual-dispatch overhead in the `400 Hz` loop, and behavior remains 100% explainable.

2. **Keeping Fast & Slow Control Loops Separate (With Geometric Thrust Projection)**
   - *Choice:* Kept the `50 Hz` trajectory/tilt planner strictly decoupled from the `400 Hz` attitude stabilizer, and scaled total propeller thrust by how closely the drone's body currently points toward the desired thrust direction.
   - *Why & Trade-off:* A quadrotor cannot move sideways until it finishes tilting. Without thrust projection, aggressive lateral commands made the drone accidentally climb ("balloon upward") during the split-second while tilting; projecting thrust fixes this cleanly while preserving realistic turning inertia.

3. **Attitude-Priority Motor Mixing & Honest Saturation Reporting**
   - *Choice:* When an aggressive maneuver would ask a propeller to spin backwards (impossible), the mixer raises all four motors uniformly to keep roll/pitch torques accurate, and logs saturation if *either* the safety limiter or the motor ceiling clips.
   - *Why & Trade-off:* Trades brief positive thrust bumps during low-throttle turns to keep the drone from losing attitude control, while guaranteeing saturation metrics cannot be artificially hidden.

4. **Bitwise Determinism & Python-to-C++ Golden-Oracle Testing**
   - *Choice:* Built an integer-period scheduler (no floating-point clock drift), precomputed wind tables, and call-order-independent RNG streams (`RngFactory`). Parallel Monte Carlo trials (`std::jthread`) pre-sample trial configs sequentially so results never depend on thread scheduling.
   - *Why & Trade-off:* Requires strict invariants and zero global RNG calls, but ensures identical seeds produce **byte-for-byte identical CSV/JSON logs** across CPU thread counts and lets the Python stack act as an exact numerical oracle verifying the C++23 engine (`< 1e-12` parity on frames, control, and 400-step MuJoCo physics; `< 1e-11` on 500-step EKF streams).

---

