cmake_minimum_required(VERSION 3.24)
project(drone_interceptor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Strict compiler warnings interface target for all user-written code.
add_library(interceptor_warnings INTERFACE)
if(MSVC)
    target_compile_options(interceptor_warnings INTERFACE /W4 /WX)
else()
    target_compile_options(interceptor_warnings INTERFACE
        -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion
    )
endif()

# --- Dependencies -------------------------------------------------------------
include(FetchContent)

# Allow older FetchContent subprojects (Eigen 3.4.0, yaml-cpp 0.8.0) under CMake 4.x.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

FetchContent_Declare(
    Eigen3
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
    GIT_SHALLOW TRUE
    SYSTEM
)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG v3.11.3
    GIT_SHALLOW TRUE
    SYSTEM
)

FetchContent_Declare(
    yaml-cpp
    GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
    GIT_TAG 0.8.0
    GIT_SHALLOW TRUE
    SYSTEM
)
set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(YAML_CPP_BUILD_CONTRIB OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.8.0
    GIT_SHALLOW TRUE
    SYSTEM
)

FetchContent_MakeAvailable(Eigen3 nlohmann_json yaml-cpp Catch2)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(SetupMuJoCo)

# --- Interceptor Core Library -------------------------------------------------
add_library(interceptor_core STATIC
    src/analysis/kpis.cpp
    src/analysis/montecarlo.cpp
    src/analysis/scenarios.cpp
    src/common/frames.cpp
    src/common/logging.cpp
    src/common/rng.cpp
    src/config/params.cpp
    src/control/command_limiter.cpp
    src/control/inner_loop.cpp
    src/control/motor_mixer.cpp
    src/control/outer_loop.cpp
    src/estimation/ekf.cpp
    src/guidance/ogl.cpp
    src/guidance/time_to_go.cpp
    src/guidance/zem.cpp
    src/pipeline/orchestrator.cpp
    src/pipeline/scheduler.cpp
    src/simulation/actuators.cpp
    src/simulation/mujoco_plant.cpp
    src/simulation/noisy_sensor.cpp
    src/simulation/trajectories.cpp
    src/simulation/wind.cpp
)
target_include_directories(interceptor_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(interceptor_core PUBLIC
    interceptor_warnings
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
    yaml-cpp::yaml-cpp
    MuJoCo::mujoco
)
target_compile_features(interceptor_core PUBLIC cxx_std_23)

# --- CLI Executables ----------------------------------------------------------
foreach(app_name IN ITEMS run_intercept run_scenarios run_montecarlo)
    add_executable(${app_name} apps/${app_name}.cpp)
    target_link_libraries(${app_name} PRIVATE interceptor_core)
    target_compile_definitions(${app_name} PRIVATE
        INTERCEPTOR_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
    )
    if(WIN32)
        add_custom_command(TARGET ${app_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:MuJoCo::mujoco>"
                "$<TARGET_FILE_DIR:${app_name}>"
        )
    endif()
endforeach()

# --- Tests --------------------------------------------------------------------
enable_testing()
include(CTest)

add_executable(interceptor_tests
    tests/smoke_test.cpp
    tests/integration/test_e2e_artifacts.cpp
    tests/integration/test_intercept.cpp
    tests/integration/test_montecarlo_batch.cpp
    tests/integration/test_mujoco_plant.cpp
    tests/integration/test_pipeline_integration.cpp
    tests/integration/test_scenario_suites.cpp
    tests/unit/test_actuators.cpp
    tests/unit/test_config.cpp
    tests/unit/test_control.cpp
    tests/unit/test_ekf.cpp
    tests/unit/test_frames.cpp
    tests/unit/test_guards.cpp
    tests/unit/test_guidance.cpp
    tests/unit/test_kpis.cpp
    tests/unit/test_logging.cpp
    tests/unit/test_montecarlo.cpp
    tests/unit/test_rng.cpp
    tests/unit/test_scenarios.cpp
    tests/unit/test_scheduler.cpp
    tests/unit/test_sensors.cpp
    tests/unit/test_trajectories.cpp
    tests/unit/test_types_contracts.cpp
    tests/unit/test_wind.cpp
    tests/unit/test_zero_alloc.cpp
)
target_link_libraries(interceptor_tests PRIVATE
    interceptor_core
    Catch2::Catch2WithMain
)
target_compile_definitions(interceptor_tests PRIVATE
    INTERCEPTOR_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
)

if(WIN32)
    # Copy mujoco.dll next to the test executable so ctest runs without PATH edits.
    add_custom_command(TARGET interceptor_tests POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:MuJoCo::mujoco>"
            "$<TARGET_FILE_DIR:interceptor_tests>"
    )
endif()

list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
include(Catch)
catch_discover_tests(interceptor_tests)
