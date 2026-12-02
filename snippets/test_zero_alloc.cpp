#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <new>

#ifdef _WIN32
#include <malloc.h>
#endif

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <mujoco/mujoco.h>

#include "interceptor/analysis/kpis.hpp"
#include "interceptor/analysis/scenarios.hpp"
#include "interceptor/common/rng.hpp"
#include "interceptor/config/constants.hpp"
#include "interceptor/config/params.hpp"
#include "interceptor/pipeline/orchestrator.hpp"
#include "interceptor/simulation/imu_sensor.hpp"
#include "interceptor/simulation/mujoco_plant.hpp"
#include "interceptor/simulation/noisy_sensor.hpp"
#include "interceptor/simulation/trajectories.hpp"

namespace {

thread_local std::size_t* g_cpp_alloc_counter = nullptr;
std::atomic<std::size_t>* g_mj_alloc_counter = nullptr;

#ifdef __GNUC__
#define INTERCEPTOR_NOINLINE [[gnu::noinline]]
#else
#define INTERCEPTOR_NOINLINE
#endif

INTERCEPTOR_NOINLINE void* tracked_malloc(std::size_t size) {
    if (g_cpp_alloc_counter != nullptr) {
        ++(*g_cpp_alloc_counter);
    }
    return std::malloc(std::max<std::size_t>(size, 1U));
}

INTERCEPTOR_NOINLINE void tracked_free(void* ptr) noexcept { std::free(ptr); }

INTERCEPTOR_NOINLINE void* tracked_aligned_malloc(std::size_t size, std::size_t alignment) {
    if (g_cpp_alloc_counter != nullptr) {
        ++(*g_cpp_alloc_counter);
    }
    const std::size_t bytes = std::max<std::size_t>(size, 1U);
    const std::size_t align = std::max<std::size_t>(alignment, sizeof(void*));
#ifdef _WIN32
    return _aligned_malloc(bytes, align);
#else
    return std::aligned_alloc(align, ((bytes + align - 1U) / align) * align);
#endif
}

INTERCEPTOR_NOINLINE void tracked_aligned_free(void* ptr) noexcept {
#ifdef _WIN32
    _aligned_free(ptr);
#else
    std::free(ptr);
#endif
}

struct AllocCountGuard {
    std::size_t count = 0U;
    std::size_t* prev = nullptr;

    AllocCountGuard() noexcept : prev(g_cpp_alloc_counter) { g_cpp_alloc_counter = &count; }
    ~AllocCountGuard() noexcept { g_cpp_alloc_counter = prev; }
    AllocCountGuard(const AllocCountGuard&) = delete;
    AllocCountGuard& operator=(const AllocCountGuard&) = delete;
};

void* mj_counting_malloc(std::size_t size) {
    if (g_mj_alloc_counter != nullptr) {
        g_mj_alloc_counter->fetch_add(1U, std::memory_order_relaxed);
    }
    return std::malloc(size);
}

void mj_counting_free(void* ptr) { std::free(ptr); }

struct MujocoAllocGuard {
    std::atomic<std::size_t> count{0U};
    void* (*prev_malloc)(std::size_t) = nullptr;
    void (*prev_free)(void*) = nullptr;

    MujocoAllocGuard() noexcept
        : prev_malloc(mju_user_malloc), prev_free(mju_user_free) {
        g_mj_alloc_counter = &count;
        mju_user_malloc = &mj_counting_malloc;
        mju_user_free = &mj_counting_free;
    }

    ~MujocoAllocGuard() noexcept {
        mju_user_malloc = prev_malloc;
        mju_user_free = prev_free;
        g_mj_alloc_counter = nullptr;
    }

    MujocoAllocGuard(const MujocoAllocGuard&) = delete;
    MujocoAllocGuard& operator=(const MujocoAllocGuard&) = delete;
};

std::filesystem::path scene_path() {
    return std::filesystem::path(INTERCEPTOR_REPO_ROOT) / "models" / "scene.xml";
}

struct TempDirGuard {
    std::filesystem::path dir;
    ~TempDirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

}  // namespace

void* operator new(std::size_t size) {
    void* p = tracked_malloc(size);
    if (p == nullptr) throw std::bad_alloc();
    return p;
}

void* operator new[](std::size_t size) {
    void* p = tracked_malloc(size);
    if (p == nullptr) throw std::bad_alloc();
    return p;
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return tracked_malloc(size);
}

void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return tracked_malloc(size);
}

void operator delete(void* ptr) noexcept { tracked_free(ptr); }
void operator delete[](void* ptr) noexcept { tracked_free(ptr); }
void operator delete(void* ptr, std::size_t) noexcept { tracked_free(ptr); }
void operator delete[](void* ptr, std::size_t) noexcept { tracked_free(ptr); }
void operator delete(void* ptr, const std::nothrow_t&) noexcept { tracked_free(ptr); }
void operator delete[](void* ptr, const std::nothrow_t&) noexcept { tracked_free(ptr); }

void* operator new(std::size_t size, std::align_val_t align) {
    void* p = tracked_aligned_malloc(size, static_cast<std::size_t>(align));
    if (p == nullptr) throw std::bad_alloc();
    return p;
}

void* operator new[](std::size_t size, std::align_val_t align) {
    void* p = tracked_aligned_malloc(size, static_cast<std::size_t>(align));
    if (p == nullptr) throw std::bad_alloc();
    return p;
}

void* operator new(std::size_t size, std::align_val_t align, const std::nothrow_t&) noexcept {
    return tracked_aligned_malloc(size, static_cast<std::size_t>(align));
}

void* operator new[](std::size_t size, std::align_val_t align, const std::nothrow_t&) noexcept {
    return tracked_aligned_malloc(size, static_cast<std::size_t>(align));
}

void operator delete(void* ptr, std::align_val_t) noexcept { tracked_aligned_free(ptr); }
void operator delete[](void* ptr, std::align_val_t) noexcept { tracked_aligned_free(ptr); }
void operator delete(void* ptr, std::size_t, std::align_val_t) noexcept {
    tracked_aligned_free(ptr);
}
void operator delete[](void* ptr, std::size_t, std::align_val_t) noexcept {
    tracked_aligned_free(ptr);
}
void operator delete(void* ptr, std::align_val_t, const std::nothrow_t&) noexcept {
    tracked_aligned_free(ptr);
}
void operator delete[](void* ptr, std::align_val_t, const std::nothrow_t&) noexcept {
    tracked_aligned_free(ptr);
}

TEST_CASE(
    "Closed-loop 400 Hz simulation performs zero heap allocations in C++ and MuJoCo step",
    "[pipeline][memory]"
) {
    using namespace interceptor;

    common::RngFactory rng(7);
    config::Params params = config::default_params();
    params.wind = simulation::gusty();
    params.sensor = simulation::realistic_sensor_params();
    params.imu = simulation::realistic_imu_params();

    auto traj = simulation::SinusoidalTrajectory::create({
        .start_position_m = Eigen::Vector3d(9.0, 0.0, 5.0),
        .drift_velocity_m_s = Eigen::Vector3d(-0.8, 0.2, 0.0),
        .amplitude_m = Eigen::Vector3d(0.0, 1.0, 0.5),
        .frequency_hz = 0.25,
    });
    REQUIRE(traj.has_value());

    auto components = pipeline::build_intercept(
        rng,
        params,
        simulation::TargetTrajectory{*traj},
        Eigen::Vector3d(0.0, 0.0, 2.0),
        scene_path()
    );
    REQUIRE(components.has_value());

    pipeline::Orchestrator orch(std::move(*components), params, 7);
    const pipeline::RunOptions run_opts{
        .num_steps = 8 * config::constants::SIM_HZ,
        .run_id = "zero_alloc_check",
        .terminate_on_intercept = true,
        .write_logs = false,
    };

    std::size_t cpp_allocs = 0U;
    std::size_t mj_allocs = 0U;
    std::expected<pipeline::RunResult, common::PipelineError> run_res =
        std::unexpected(common::PipelineError::contract("uninitialized"));
    {
        MujocoAllocGuard mj_guard;
        AllocCountGuard cpp_guard;
        run_res = orch.run(run_opts);
        cpp_allocs = cpp_guard.count;
        mj_allocs = mj_guard.count.load(std::memory_order_relaxed);
    }

    REQUIRE(run_res.has_value());
    REQUIRE(run_res->num_steps > 400);
    REQUIRE(run_res->min_range_m <= config::constants::R_MISS_MAX_M);
    REQUIRE(cpp_allocs == 0U);
    REQUIRE(mj_allocs == 0U);
}

TEST_CASE(
    "Closed-loop 400 Hz ReactiveEvader performs zero heap allocations in C++ and MuJoCo step",
    "[pipeline][memory][diverse]"
) {
    using namespace interceptor;

    common::RngFactory rng(19);
    config::Params params = config::default_params();
    params.wind = simulation::gusty();
    params.sensor = simulation::realistic_sensor_params();
    params.imu = simulation::realistic_imu_params();

    auto evader = simulation::ReactiveEvader::create({
        .start_position_m = Eigen::Vector3d(10.0, 1.0, 5.0),
        .initial_velocity_m_s = Eigen::Vector3d(-1.5, 0.5, 0.0),
        .trigger_range_m = 6.0,
        .max_evasive_accel_m_s2 = 6.5,
        .max_speed_m_s = 11.0,
        .min_altitude_m = 1.5,
    });
    REQUIRE(evader.has_value());
    auto fallback = simulation::StaticTrajectory::create(evader->position_m());
    REQUIRE(fallback.has_value());

    auto components = pipeline::build_intercept(
        rng,
        params,
        simulation::TargetTrajectory{*fallback},
        Eigen::Vector3d(0.0, 0.0, 2.0),
        scene_path(),
        *evader
    );
    REQUIRE(components.has_value());

    pipeline::Orchestrator orch(std::move(*components), params, 19);
    const pipeline::RunOptions run_opts{
        .num_steps = 10 * config::constants::SIM_HZ,
        .run_id = "zero_alloc_reactive",
        .terminate_on_intercept = true,
        .write_logs = false,
    };

    std::size_t cpp_allocs = 0U;
    std::size_t mj_allocs = 0U;
    std::expected<pipeline::RunResult, common::PipelineError> run_res =
        std::unexpected(common::PipelineError::contract("uninitialized"));
    {
        MujocoAllocGuard mj_guard;
        AllocCountGuard cpp_guard;
        run_res = orch.run(run_opts);
        cpp_allocs = cpp_guard.count;
        mj_allocs = mj_guard.count.load(std::memory_order_relaxed);
    }

    REQUIRE(run_res.has_value());
    REQUIRE(run_res->num_steps > 400);
    REQUIRE(run_res->min_range_m <= config::constants::R_MISS_MAX_M);
    REQUIRE(cpp_allocs == 0U);
    REQUIRE(mj_allocs == 0U);
}

TEST_CASE(
    "In-memory headless KPI computation matches disk CSV KPI computation",
    "[analysis][memory]"
) {
    using namespace interceptor;

    const std::filesystem::path tmp =
        std::filesystem::temp_directory_path() / "interceptor_test_in_mem_kpis";
    TempDirGuard cleanup{tmp};

    const std::filesystem::path yaml_path =
        std::filesystem::path(INTERCEPTOR_REPO_ROOT) / "scenarios" / "stress" /
        "sinusoidal_3d_spiral.yaml";
    const auto sc = analysis::load_scenario(yaml_path);
    REQUIRE(sc.has_value());

    const auto disk_res = analysis::run_scenario(*sc, tmp, scene_path(), true);
    const auto mem_res = analysis::run_scenario(*sc, tmp, scene_path(), false);
    REQUIRE(disk_res.has_value());
    REQUIRE(mem_res.has_value());

    REQUIRE(mem_res->run.log_path.empty());
    REQUIRE(mem_res->run.snapshot_path.empty());
    REQUIRE(mem_res->run.num_steps == disk_res->run.num_steps);
    REQUIRE(mem_res->kpis.miss_distance_m == Catch::Approx(disk_res->kpis.miss_distance_m).margin(1.0e-7));
    REQUIRE(mem_res->kpis.time_to_intercept_s == Catch::Approx(disk_res->kpis.time_to_intercept_s).margin(1.0e-7));
    REQUIRE(mem_res->kpis.z_overshoot_m == Catch::Approx(disk_res->kpis.z_overshoot_m).margin(1.0e-7));
    REQUIRE(mem_res->kpis.command_saturation_frac == Catch::Approx(disk_res->kpis.command_saturation_frac).margin(1.0e-9));
    REQUIRE(mem_res->kpis.max_target_speed_kmh == Catch::Approx(disk_res->kpis.max_target_speed_kmh).margin(1.0e-5));
    REQUIRE(mem_res->kpis.success() == disk_res->kpis.success());
}
