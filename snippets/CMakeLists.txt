cmake_minimum_required(VERSION 3.24)
project(drone_interceptor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(INTERCEPTOR_SANITIZER "NONE" CACHE STRING "Sanitizer instrumentation: NONE, ASAN_UBSAN, TSAN")
set_property(CACHE INTERCEPTOR_SANITIZER PROPERTY STRINGS NONE ASAN_UBSAN TSAN)
option(INTERCEPTOR_BUILD_FUZZER "Build libFuzzer config parser fuzz target (requires Clang)" OFF)

# Strict compiler warnings interface target for all user-written code.
add_library(interceptor_warnings INTERFACE)
if(MSVC)
    target_compile_options(interceptor_warnings INTERFACE /W4 /WX /bigobj)
else()
    target_compile_options(interceptor_warnings INTERFACE
        -Wall -Wextra -Wpedantic -Werror -Wconversion -Wsign-conversion
    )
    if(WIN32 AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        target_compile_options(interceptor_warnings INTERFACE -Wa,-mbig-obj)
    endif()
endif()

add_library(interceptor_sanitizers INTERFACE)
if(INTERCEPTOR_SANITIZER STREQUAL "ASAN_UBSAN")
    if(MSVC)
        target_compile_options(interceptor_sanitizers INTERFACE /fsanitize=address)
    else()
        target_compile_options(interceptor_sanitizers INTERFACE
            -fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all
        )
        target_link_options(interceptor_sanitizers INTERFACE
            -fsanitize=address,undefined -fno-sanitize-recover=all
        )
    endif()
elseif(INTERCEPTOR_SANITIZER STREQUAL "TSAN")
    if(MSVC)
        message(FATAL_ERROR "TSAN is only supported with GCC/Clang on Linux/macOS.")
    endif()
    target_compile_options(interceptor_sanitizers INTERFACE
        -fsanitize=thread -fno-omit-frame-pointer
    )
    target_link_options(interceptor_sanitizers INTERFACE -fsanitize=thread)
elseif(NOT INTERCEPTOR_SANITIZER STREQUAL "NONE")
    message(FATAL_ERROR "Unknown INTERCEPTOR_SANITIZER='${INTERCEPTOR_SANITIZER}'.")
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

function(interceptor_configure_runtime target_name)
    if(WIN32)
        add_custom_command(TARGET ${target_name} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "$<TARGET_FILE:MuJoCo::mujoco>"
                "$<TARGET_FILE_DIR:${target_name}>"
        )
    elseif(DEFINED MUJOCO_LIB_DIR)
        set_target_properties(${target_name} PROPERTIES
            BUILD_RPATH "${MUJOCO_LIB_DIR}"
            INSTALL_RPATH "${MUJOCO_LIB_DIR}"
        )
    endif()
endfunction()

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
    src/control/disturbance_observer.cpp
    src/control/inner_loop.cpp
    src/control/motor_mixer.cpp
    src/control/outer_loop.cpp
    src/estimation/attitude_observer.cpp
    src/estimation/ekf.cpp
    src/estimation/imm.cpp
    src/guidance/ogl.cpp
    src/guidance/time_to_go.cpp
    src/guidance/zem.cpp
    src/pipeline/orchestrator.cpp
    src/pipeline/scheduler.cpp
    src/simulation/actuators.cpp
    src/simulation/imu_sensor.cpp
    src/simulation/mujoco_plant.cpp
    src/simulation/noisy_sensor.cpp
    src/simulation/trajectories.cpp
    src/simulation/wind.cpp
)
target_include_directories(interceptor_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(interceptor_core PUBLIC
    interceptor_warnings
    interceptor_sanitizers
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
    interceptor_configure_runtime(${app_name})
endforeach()

# --- Shared C API (live interactive manual target control / Python bindings) --
if(INTERCEPTOR_SANITIZER STREQUAL "NONE")
    add_library(interceptor_capi SHARED src/c_api.cpp)
    target_link_libraries(interceptor_capi PRIVATE interceptor_core)
    set_target_properties(interceptor_capi PROPERTIES PREFIX "")
    if(WIN32 AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        target_link_options(interceptor_capi PRIVATE
            -static-libgcc
            -static-libstdc++
            -Wl,-Bstatic,--whole-archive
            -lwinpthread
            -Wl,--no-whole-archive,-Bdynamic
        )
    endif()
    interceptor_configure_runtime(interceptor_capi)
endif()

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
    tests/unit/test_config_fuzz_regression.cpp
    tests/unit/test_control.cpp
    tests/unit/test_ekf.cpp
    tests/unit/test_frames.cpp
    tests/unit/test_guards.cpp
    tests/unit/test_guidance.cpp
    tests/unit/test_imu.cpp
    tests/unit/test_imm.cpp
    tests/unit/test_kpis.cpp
    tests/unit/test_logging.cpp
    tests/unit/test_montecarlo.cpp
    tests/unit/test_observers.cpp
    tests/unit/test_rng.cpp
    tests/unit/test_scenarios.cpp
    tests/unit/test_scheduler.cpp
    tests/unit/test_sensors.cpp
    tests/unit/test_trajectories.cpp
    tests/unit/test_types_contracts.cpp
    tests/unit/test_wind.cpp
)
target_link_libraries(interceptor_tests PRIVATE
    interceptor_core
    Catch2::Catch2WithMain
)
target_compile_definitions(interceptor_tests PRIVATE
    INTERCEPTOR_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
)
interceptor_configure_runtime(interceptor_tests)

list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
include(Catch)
catch_discover_tests(interceptor_tests)

# Global operator new hooks conflict with ASan/TSan runtime interceptors, so isolate
# test_zero_alloc into its own test binary built only in unsanitized configurations.
if(INTERCEPTOR_SANITIZER STREQUAL "NONE")
    add_executable(interceptor_zero_alloc_tests
        tests/unit/test_zero_alloc.cpp
    )
    target_link_libraries(interceptor_zero_alloc_tests PRIVATE
        interceptor_core
        Catch2::Catch2WithMain
    )
    target_compile_definitions(interceptor_zero_alloc_tests PRIVATE
        INTERCEPTOR_REPO_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/.."
    )
    interceptor_configure_runtime(interceptor_zero_alloc_tests)
    catch_discover_tests(interceptor_zero_alloc_tests)
endif()

# --- Config Parser Fuzzer (Clang libFuzzer) -----------------------------------
if(INTERCEPTOR_BUILD_FUZZER)
    add_executable(config_parser_fuzzer fuzz/config_parser_fuzzer.cpp)
    target_link_libraries(config_parser_fuzzer PRIVATE interceptor_core)
    target_compile_options(config_parser_fuzzer PRIVATE
        -fsanitize=fuzzer,address,undefined -fno-omit-frame-pointer
    )
    target_link_options(config_parser_fuzzer PRIVATE
        -fsanitize=fuzzer,address,undefined
    )
    interceptor_configure_runtime(config_parser_fuzzer)
endif()
