#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
  #ifdef AYEX_FLIGHT_BRIDGE_BUILD
    #define AYEX_BRIDGE_API __declspec(dllexport)
  #else
    #define AYEX_BRIDGE_API __declspec(dllimport)
  #endif
#else
  #define AYEX_BRIDGE_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define AYEX_FLIGHT_BRIDGE_ABI_VERSION 0x00050200u

typedef void* AyexFlightBridgeHandle;

typedef enum AyexBridgeResult {
    AYEX_BRIDGE_OK = 0,
    AYEX_BRIDGE_INVALID_ARGUMENT = 1,
    AYEX_BRIDGE_BAD_STRUCT_SIZE = 2,
    AYEX_BRIDGE_INTERNAL_ERROR = 3,
    AYEX_BRIDGE_NONFINITE_INPUT = 4
} AyexBridgeResult;

typedef enum AyexBridgeRequest {
    AYEX_REQUEST_NONE = 0,
    AYEX_REQUEST_ARM = 1,
    AYEX_REQUEST_DISARM = 2,
    AYEX_REQUEST_TRANSITION_FORWARD = 3,
    AYEX_REQUEST_TRANSITION_BACK = 4,
    AYEX_REQUEST_LAND = 5,
    AYEX_REQUEST_ABORT = 6,
    AYEX_REQUEST_RESET_ABORT = 7
} AyexBridgeRequest;

typedef struct AyexBridgeInputV2 {
    uint32_t struct_size;
    uint32_t request;
    uint8_t airspeed_valid;
    uint8_t navigation_valid;
    uint8_t reserved0;
    uint8_t reserved1;
    double dt_seconds;
    double gyro_x_rad_s;
    double gyro_y_rad_s;
    double gyro_z_rad_s;
    double accel_x_m_s2;
    double accel_y_m_s2;
    double accel_z_m_s2;
    double altitude_m;
    double vertical_velocity_m_s;
    double true_airspeed_m_s;
    double airspeed_age_s;
    double navigation_velocity_x_m_s;
    double navigation_velocity_y_m_s;
    double navigation_velocity_z_m_s;
    double navigation_age_s;
} AyexBridgeInputV2;

typedef struct AyexBridgeOutputV2 {
    uint32_t struct_size;
    uint32_t mode;
    uint32_t abort_reason;
    uint32_t event_kind;
    uint32_t event_from_mode;
    uint32_t event_to_mode;
    uint8_t command_accepted;
    uint8_t estimator_initialized;
    uint8_t reserved0;
    uint8_t reserved1;
    double estimated_roll_rad;
    double estimated_pitch_rad;
    double estimated_yaw_rad;
    double left_thrust_n;
    double right_thrust_n;
    double left_tilt_rad;
    double right_tilt_rad;
    double aileron_rad;
    double elevator_rad;
    double rudder_rad;
    double commanded_base_tilt_rad;
    double transition_progress;
    double transition_hover_authority;
    double transition_fixed_wing_authority;
    double rotor_hover_authority;
    double surface_authority;
    double hover_roll_target_rad;
    double hover_pitch_target_rad;
    double fixed_wing_pitch_target_rad;
    double target_airspeed_m_s;
    double elapsed_time_s;
} AyexBridgeOutputV2;

AYEX_BRIDGE_API uint32_t ayex_flight_bridge_abi_version(void);
AYEX_BRIDGE_API size_t ayex_flight_bridge_input_size(void);
AYEX_BRIDGE_API size_t ayex_flight_bridge_output_size(void);
AYEX_BRIDGE_API AyexFlightBridgeHandle ayex_flight_bridge_create(void);
AYEX_BRIDGE_API void ayex_flight_bridge_destroy(AyexFlightBridgeHandle handle);
AYEX_BRIDGE_API AyexBridgeResult ayex_flight_bridge_reset(AyexFlightBridgeHandle handle);
AYEX_BRIDGE_API AyexBridgeResult ayex_flight_bridge_set_target_altitude(
    AyexFlightBridgeHandle handle, double altitude_m);
AYEX_BRIDGE_API AyexBridgeResult ayex_flight_bridge_set_gyro_bias(
    AyexFlightBridgeHandle handle, double x_rad_s, double y_rad_s, double z_rad_s);
AYEX_BRIDGE_API AyexBridgeResult ayex_flight_bridge_step(
    AyexFlightBridgeHandle handle,
    const AyexBridgeInputV2* input,
    AyexBridgeOutputV2* output);

#ifdef __cplusplus
}
#endif
