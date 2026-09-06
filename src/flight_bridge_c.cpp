#include "ayex/flight_bridge_c.h"

#include "ayex/hybrid.hpp"

#include <cmath>
#include <memory>
#include <new>

namespace {

struct BridgeState {
    ayex::HybridVehicleParameters vehicle{};
    ayex::ControllerParameters hover_parameters{};
    ayex::FixedWingControllerParameters fixed_parameters{};
    ayex::TransitionParameters transition_parameters{};
    ayex::HybridControllerParameters hybrid_parameters{};
    ayex::EstimatorParameters estimator_parameters{};
    ayex::AttitudeEstimator estimator{estimator_parameters};
    std::unique_ptr<ayex::HybridFlightController> controller{};
    ayex::Vec3 gyro_bias{};
    double elapsed_time_s{0.0};

    BridgeState() { rebuild_controller(); }

    void rebuild_controller() {
        controller = std::make_unique<ayex::HybridFlightController>(
            vehicle,
            hover_parameters,
            fixed_parameters,
            transition_parameters,
            hybrid_parameters);
        controller->reset();
    }

    void reset() {
        estimator = ayex::AttitudeEstimator(estimator_parameters);
        estimator.reset();
        estimator.set_gyro_bias(gyro_bias);
        rebuild_controller();
        elapsed_time_s = 0.0;
    }
};

[[nodiscard]] BridgeState* state(AyexFlightBridgeHandle handle) {
    return reinterpret_cast<BridgeState*>(handle);
}

[[nodiscard]] bool is_finite(double value) { return std::isfinite(value); }

[[nodiscard]] bool input_finite(const AyexBridgeInputV2& in) {
    return is_finite(in.dt_seconds) && in.dt_seconds > 0.0 && in.dt_seconds <= 0.1 &&
           is_finite(in.gyro_x_rad_s) && is_finite(in.gyro_y_rad_s) && is_finite(in.gyro_z_rad_s) &&
           is_finite(in.accel_x_m_s2) && is_finite(in.accel_y_m_s2) && is_finite(in.accel_z_m_s2) &&
           is_finite(in.altitude_m) && is_finite(in.vertical_velocity_m_s) &&
           is_finite(in.true_airspeed_m_s) && is_finite(in.airspeed_age_s) &&
           is_finite(in.navigation_velocity_x_m_s) &&
           is_finite(in.navigation_velocity_y_m_s) &&
           is_finite(in.navigation_velocity_z_m_s) && is_finite(in.navigation_age_s);
}

[[nodiscard]] ayex::FlightCommand command_from(uint32_t request) {
    switch (request) {
        case AYEX_REQUEST_ARM: return ayex::FlightCommand::Arm;
        case AYEX_REQUEST_DISARM: return ayex::FlightCommand::Disarm;
        case AYEX_REQUEST_TRANSITION_FORWARD: return ayex::FlightCommand::TransitionForward;
        case AYEX_REQUEST_TRANSITION_BACK: return ayex::FlightCommand::TransitionBack;
        case AYEX_REQUEST_LAND: return ayex::FlightCommand::Land;
        case AYEX_REQUEST_ABORT: return ayex::FlightCommand::Abort;
        case AYEX_REQUEST_RESET_ABORT: return ayex::FlightCommand::ResetAbort;
        case AYEX_REQUEST_NONE:
        default: return ayex::FlightCommand::None;
    }
}

}  // namespace

extern "C" {

uint32_t ayex_flight_bridge_abi_version(void) {
    return AYEX_FLIGHT_BRIDGE_ABI_VERSION;
}

size_t ayex_flight_bridge_input_size(void) { return sizeof(AyexBridgeInputV2); }
size_t ayex_flight_bridge_output_size(void) { return sizeof(AyexBridgeOutputV2); }

AyexFlightBridgeHandle ayex_flight_bridge_create(void) {
    try {
        return reinterpret_cast<AyexFlightBridgeHandle>(new BridgeState{});
    } catch (...) {
        return nullptr;
    }
}

void ayex_flight_bridge_destroy(AyexFlightBridgeHandle handle) {
    delete state(handle);
}

AyexBridgeResult ayex_flight_bridge_reset(AyexFlightBridgeHandle handle) {
    if (handle == nullptr) return AYEX_BRIDGE_INVALID_ARGUMENT;
    try {
        state(handle)->reset();
        return AYEX_BRIDGE_OK;
    } catch (...) {
        return AYEX_BRIDGE_INTERNAL_ERROR;
    }
}

AyexBridgeResult ayex_flight_bridge_set_target_altitude(
    AyexFlightBridgeHandle handle,
    double altitude_m) {
    if (handle == nullptr || !is_finite(altitude_m) || altitude_m <= 0.0) {
        return AYEX_BRIDGE_INVALID_ARGUMENT;
    }
    try {
        auto* bridge = state(handle);
        bridge->hybrid_parameters.target_altitude_m = altitude_m;
        bridge->rebuild_controller();
        return AYEX_BRIDGE_OK;
    } catch (...) {
        return AYEX_BRIDGE_INTERNAL_ERROR;
    }
}

AyexBridgeResult ayex_flight_bridge_set_gyro_bias(
    AyexFlightBridgeHandle handle,
    double x_rad_s,
    double y_rad_s,
    double z_rad_s) {
    if (handle == nullptr || !is_finite(x_rad_s) || !is_finite(y_rad_s) || !is_finite(z_rad_s)) {
        return AYEX_BRIDGE_INVALID_ARGUMENT;
    }
    auto* bridge = state(handle);
    bridge->gyro_bias = {x_rad_s, y_rad_s, z_rad_s};
    bridge->estimator.set_gyro_bias(bridge->gyro_bias);
    return AYEX_BRIDGE_OK;
}

AyexBridgeResult ayex_flight_bridge_step(
    AyexFlightBridgeHandle handle,
    const AyexBridgeInputV2* input,
    AyexBridgeOutputV2* output) {
    if (handle == nullptr || input == nullptr || output == nullptr) {
        return AYEX_BRIDGE_INVALID_ARGUMENT;
    }
    if (input->struct_size != sizeof(AyexBridgeInputV2) ||
        output->struct_size != sizeof(AyexBridgeOutputV2)) {
        return AYEX_BRIDGE_BAD_STRUCT_SIZE;
    }
    if (!input_finite(*input)) return AYEX_BRIDGE_NONFINITE_INPUT;

    try {
        auto* bridge = state(handle);
        const ayex::ImuSample imu{
            {input->gyro_x_rad_s, input->gyro_y_rad_s, input->gyro_z_rad_s},
            {input->accel_x_m_s2, input->accel_y_m_s2, input->accel_z_m_s2}};
        if (!bridge->estimator.initialized()) {
            bridge->estimator.initialize_from_accelerometer(imu);
        }
        // Accelerometer tilt correction is trustworthy only in genuinely
        // low-dynamic hover. During conversion flight, forward acceleration
        // is specific force, not a new gravity direction. The standalone
        // simulator already follows this rule; the C ABI must expose the
        // exact same estimator policy so an external plant does not corrupt
        // attitude simply because it accelerates.
        const ayex::FlightMode estimator_mode =
            bridge->controller->transition_manager().mode();
        const double horizontal_ground_speed = std::hypot(
            input->navigation_velocity_x_m_s,
            input->navigation_velocity_y_m_s);
        const bool low_dynamic_hover =
            (estimator_mode == ayex::FlightMode::Disarmed ||
             estimator_mode == ayex::FlightMode::Hover) &&
            input->true_airspeed_m_s < 0.25 &&
            (!input->navigation_valid || horizontal_ground_speed < 0.35);
        bridge->estimator.update(
            imu,
            input->dt_seconds,
            low_dynamic_hover ? 1.0 : 0.0);

        const ayex::AltitudeSample altitude{
            input->altitude_m,
            input->vertical_velocity_m_s};
        const ayex::AirspeedSample airspeed{
            std::max(0.0, input->true_airspeed_m_s),
            input->airspeed_valid != 0U,
            std::max(0.0, input->airspeed_age_s)};
        const ayex::NavigationSample navigation{
            {input->navigation_velocity_x_m_s,
             input->navigation_velocity_y_m_s,
             input->navigation_velocity_z_m_s},
            input->navigation_valid != 0U,
            std::max(0.0, input->navigation_age_s)};

        const auto result = bridge->controller->update(
            command_from(input->request),
            bridge->estimator.attitude(),
            imu,
            altitude,
            airspeed,
            navigation,
            input->dt_seconds);
        bridge->elapsed_time_s += input->dt_seconds;
        const ayex::Vec3 euler = bridge->estimator.attitude().to_euler();

        output->mode = static_cast<uint32_t>(result.transition.mode);
        output->abort_reason = static_cast<uint32_t>(result.transition.abort_reason);
        output->event_kind = static_cast<uint32_t>(result.transition.event.kind);
        output->event_from_mode = static_cast<uint32_t>(result.transition.event.from);
        output->event_to_mode = static_cast<uint32_t>(result.transition.event.to);
        output->command_accepted = result.transition.command_accepted ? 1U : 0U;
        output->estimator_initialized = bridge->estimator.initialized() ? 1U : 0U;
        output->reserved0 = 0U;
        output->reserved1 = 0U;
        output->estimated_roll_rad = euler.x;
        output->estimated_pitch_rad = euler.y;
        output->estimated_yaw_rad = euler.z;
        output->left_thrust_n = result.actuators.left_thrust_n;
        output->right_thrust_n = result.actuators.right_thrust_n;
        output->left_tilt_rad = result.actuators.left_tilt_rad;
        output->right_tilt_rad = result.actuators.right_tilt_rad;
        output->aileron_rad = result.actuators.surfaces.aileron_rad;
        output->elevator_rad = result.actuators.surfaces.elevator_rad;
        output->rudder_rad = result.actuators.surfaces.rudder_rad;
        output->commanded_base_tilt_rad = result.transition.commanded_tilt_rad;
        output->transition_progress = result.transition.transition_progress;
        output->transition_hover_authority = result.transition.hover_authority;
        output->transition_fixed_wing_authority = result.transition.fixed_wing_authority;
        output->rotor_hover_authority = result.rotor_hover_authority;
        output->surface_authority = result.surface_authority;
        output->hover_roll_target_rad = result.hover_roll_target_rad;
        output->hover_pitch_target_rad = result.hover_pitch_target_rad;
        output->fixed_wing_pitch_target_rad = result.fixed_wing.pitch_target_rad;
        output->target_airspeed_m_s = bridge->hybrid_parameters.cruise_airspeed_m_s;
        output->elapsed_time_s = bridge->elapsed_time_s;
        return AYEX_BRIDGE_OK;
    } catch (...) {
        return AYEX_BRIDGE_INTERNAL_ERROR;
    }
}

}  // extern "C"
