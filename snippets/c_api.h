#pragma once

/// Minimal C ABI exposing step-by-step closed-loop execution of the C++23 GNC
/// pipeline (`Orchestrator`) for interactive target steering (e.g. live MuJoCo
/// viewer in Python via ctypes).

#include <stdint.h>

#if defined(_WIN32)
#  if defined(INTERCEPTOR_CAPI_EXPORTS)
#    define IC_API __declspec(dllexport)
#  else
#    define IC_API __declspec(dllimport)
#  endif
#else
#  define IC_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct IcSession IcSession;

typedef struct IcStepState {
    int32_t step_index;
    double sim_time_s;
    double interceptor_pos[3];
    double interceptor_quat[4];  // [w, x, y, z]
    double target_pos[3];
    double est_rel_pos[3];
    double est_gyro_bias[3];
    double dob_accel[3];
    double imm_probs[3];
    double range_m;
    double min_range_m;
    double att_err_deg;
    int32_t est_valid;
    int32_t saturated;
    int32_t intercepted;
    int32_t error_code;  // 0 = continue, 1 = intercepted, < 0 = error
} IcStepState;

/// Create a closed-loop interactive session.
/// Returns NULL on error (details stored in `error_buf` if non-NULL).
IC_API IcSession* ic_session_create(
    const char* params_yaml_path,
    const char* scene_xml_path,
    uint64_t seed,
    double start_x,
    double start_y,
    double start_z,
    double target_x,
    double target_y,
    double target_z,
    const char* run_dir_or_null,
    int32_t write_telemetry,
    int32_t terminate_on_intercept,
    char* error_buf,
    int32_t error_buf_len
);

/// Advance physics & C++ GNC pipeline by one 400 Hz tick using the caller-supplied
/// world target position `[target_x, target_y, target_z]`.
IC_API IcStepState ic_session_step(
    IcSession* session,
    double target_x,
    double target_y,
    double target_z
);

/// Simulation tick frequency [Hz] (400 Hz).
IC_API int32_t ic_sim_hz(void);

/// Maximum allowed miss distance KPI threshold [m].
IC_API double ic_miss_max_m(void);

/// Return the last error string for a session (empty if none).
IC_API const char* ic_session_last_error(const IcSession* session);

/// Flush and close any open CSV loggers before destroying the session.
IC_API void ic_session_finalize(IcSession* session);

/// Destroy session cleanly (safe to pass NULL).
IC_API void ic_session_destroy(IcSession* session);

#ifdef __cplusplus
}
#endif
