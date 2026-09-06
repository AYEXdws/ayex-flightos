#pragma once

#include "ayex/flightos.hpp"
#include "ayex/transition.hpp"

#include <cstdint>
#include <random>

namespace ayex {

struct AerodynamicParameters {
    double air_density_kg_m3{1.225};
    double wing_area_m2{0.285};
    double wing_span_m{0.95};
    double mean_chord_m{0.30};
    double wing_incidence_rad{3.0*kDegToRad};

    double lift_coefficient_zero{0.24};
    double lift_curve_slope_per_rad{4.7};
    double max_lift_coefficient{1.25};
    double stall_angle_rad{15.0*kDegToRad};
    double post_stall_lift_fraction{0.55};
    double drag_coefficient_zero{0.045};
    double induced_drag_factor{0.070};
    double side_force_beta_per_rad{0.55};

    double roll_beta_per_rad{-0.08};
    double roll_rate_derivative{-0.42};
    double roll_aileron_per_rad{0.72};
    double pitch_moment_zero{-0.038};
    double pitch_alpha_per_rad{0.72};
    double pitch_rate_derivative{-5.5};
    double pitch_elevator_per_rad{0.92};
    double elevator_propwash_pa_per_forward_thrust_n{2.7};
    double yaw_beta_per_rad{0.10};
    double yaw_rate_derivative{-0.28};
    double yaw_rudder_per_rad{0.42};
};

struct HybridVehicleParameters {
    VehicleParameters body{};
    AerodynamicParameters aero{};
    double min_physical_tilt_rad{-28.0*kDegToRad};
    double max_physical_tilt_rad{95.0*kDegToRad};
    double surface_time_constant_s{0.055};
    double max_surface_rate_rad_s{520.0*kDegToRad};
    double max_aileron_rad{24.0*kDegToRad};
    double max_elevator_rad{22.0*kDegToRad};
    double max_rudder_rad{24.0*kDegToRad};
};

struct SurfaceCommand {
    double aileron_rad{0.0};
    double elevator_rad{0.0};
    double rudder_rad{0.0};
};

struct HybridActuatorCommand {
    double left_thrust_n{0.0};
    double right_thrust_n{0.0};
    double left_tilt_rad{0.0};
    double right_tilt_rad{0.0};
    SurfaceCommand surfaces{};
};

struct HybridActuatorState : HybridActuatorCommand {};

struct AirDataState {
    double true_airspeed_m_s{0.0};
    double angle_of_attack_rad{0.0};
    double sideslip_rad{0.0};
    double dynamic_pressure_pa{0.0};
    double lift_n{0.0};
    double drag_n{0.0};
    double lift_coefficient{0.0};
    double drag_coefficient{0.0};
};

class HybridTiltrotorSim {
public:
    explicit HybridTiltrotorSim(HybridVehicleParameters parameters = {})
        : parameters_(parameters) {}

    void reset(const VehicleState& initial_state = {});
    void set_faults(const ActuatorFaults& faults) { faults_ = faults; }
    void step(
        const HybridActuatorCommand& command,
        const EnvironmentInput& environment,
        double dt_seconds);

    [[nodiscard]] const VehicleState& state() const { return state_; }
    [[nodiscard]] const HybridActuatorState& actuators() const { return actuators_; }
    [[nodiscard]] const AirDataState& air_data() const { return air_data_; }

private:
    [[nodiscard]] static double first_order(double current, double target, double tau, double dt);
    [[nodiscard]] double tilt_step(double current, double target, bool stuck, double dt) const;
    [[nodiscard]] double surface_step(double current, double target, double limit, double dt) const;
    void calculate_aerodynamics(
        const EnvironmentInput& environment,
        Vec3& force_body_n,
        Vec3& torque_body_n_m);

    HybridVehicleParameters parameters_{};
    VehicleState state_{};
    HybridActuatorState actuators_{};
    AirDataState air_data_{};
    ActuatorFaults faults_{};
};

struct AirspeedSensorParameters {
    double noise_std_m_s{0.045};
    double bias_m_s{0.03};
};

struct NavigationSample {
    Vec3 velocity_world_m_s{};
    bool valid{true};
    double age_s{0.0};
};

struct NavigationSensorParameters {
    Vec3 velocity_bias_m_s{0.012, -0.010, 0.004};
    double horizontal_velocity_noise_std_m_s{0.035};
    double vertical_velocity_noise_std_m_s{0.018};
};

class VirtualNavigationSensor {
public:
    VirtualNavigationSensor(
        NavigationSensorParameters parameters = {},
        std::uint64_t seed = 42)
        : parameters_(parameters), random_(seed) {}

    [[nodiscard]] NavigationSample sample(
        const VehicleState& state,
        bool valid = true,
        double age_s = 0.0);

private:
    NavigationSensorParameters parameters_{};
    std::mt19937_64 random_{};
    std::normal_distribution<double> normal_{0.0, 1.0};
};

class VirtualAirspeedSensor {
public:
    VirtualAirspeedSensor(AirspeedSensorParameters parameters = {}, std::uint64_t seed = 42)
        : parameters_(parameters), random_(seed) {}
    [[nodiscard]] AirspeedSample sample(const AirDataState& air_data, bool valid = true, double age_s = 0.0);
private:
    AirspeedSensorParameters parameters_{};
    std::mt19937_64 random_{};
    std::normal_distribution<double> normal_{0.0, 1.0};
};

struct FixedWingControllerParameters {
    double target_airspeed_m_s{12.5};
    double base_total_thrust_n{2.2};
    double airspeed_kp_n_per_m_s{0.62};
    double airspeed_ki_n_per_m{0.16};
    double airspeed_integral_limit_m{8.0};

    double altitude_to_pitch_rad_per_m{2.2*kDegToRad};
    double vertical_velocity_to_pitch_rad_per_m_s{2.8*kDegToRad};
    double max_pitch_target_rad{10.0*kDegToRad};
    double roll_kp{1.9};
    double roll_rate_kd_s{0.26};
    double pitch_kp{1.65};
    double pitch_rate_kd_s{0.30};
    double yaw_rate_kd_s{0.20};
};

struct FixedWingControlOutput {
    double thrust_per_motor_n{0.0};
    SurfaceCommand surfaces{};
    double pitch_target_rad{0.0};
};

class FixedWingController {
public:
    FixedWingController(
        HybridVehicleParameters vehicle = {},
        FixedWingControllerParameters parameters = {})
        : vehicle_(vehicle), parameters_(parameters) {}

    void reset();
    [[nodiscard]] FixedWingControlOutput update(
        double target_altitude_m,
        double target_airspeed_m_s,
        const Quaternion& estimated_attitude,
        const ImuSample& imu,
        const AltitudeSample& altitude,
        const AirspeedSample& airspeed,
        double dt_seconds,
        double integration_scale = 1.0);

private:
    HybridVehicleParameters vehicle_{};
    FixedWingControllerParameters parameters_{};
    double airspeed_integral_m_{0.0};
};

struct HybridControllerParameters {
    double target_altitude_m{12.0};
    double cruise_airspeed_m_s{12.5};
    double abort_max_cosine_compensation{4.0};
    double hover_velocity_to_tilt_rad_per_m_s{4.0*kDegToRad};
    // A proportional velocity loop alone must drift in steady wind to create
    // a counter-tilt. This bounded integral removes that steady-state drift.
    double hover_velocity_integral_to_tilt_rad_per_m{0.8*kDegToRad};
    // At the configured 0.8 deg/m gain, 18 m contributes at most 14.4 deg.
    // Together with the proportional term this can use the 20-degree
    // station-keeping envelope under the motor-degradation + wind case while
    // remaining below the allocator's 25-degree physical hover limit.
    double hover_velocity_integral_limit_m{18.0};
    double hover_velocity_integral_enable_speed_m_s{3.0};
    double abort_velocity_integral_enable_speed_m_s{5.5};
    double hover_velocity_integral_delay_s{1.0};
    double abort_velocity_integral_delay_s{0.50};
    double hover_velocity_integral_min_authority{0.45};
    double hover_velocity_integral_leak_per_s{0.20};
    double max_hover_brake_tilt_rad{20.0*kDegToRad};
    double max_transition_brake_tilt_rad{7.0*kDegToRad};
    double max_abort_brake_tilt_rad{20.0*kDegToRad};
    double abort_surface_speed_start_m_s{3.0};
    double abort_surface_speed_full_m_s{8.0};
    double max_navigation_age_s{0.25};
};

struct HybridControlOutput {
    TransitionOutput transition{};
    ControlOutput hover{};
    FixedWingControlOutput fixed_wing{};
    HybridActuatorCommand actuators{};
    // Control authority is intentionally decoupled during abort recovery.
    // Rotor vertical authority may coexist with aerodynamic surface authority.
    double rotor_hover_authority{1.0};
    double surface_authority{0.0};
    double hover_roll_target_rad{0.0};
    double hover_pitch_target_rad{0.0};
};

class HybridFlightController {
public:
    HybridFlightController(
        HybridVehicleParameters vehicle = {},
        ControllerParameters hover_controller = {},
        FixedWingControllerParameters fixed_wing_controller = {},
        TransitionParameters transition = {},
        HybridControllerParameters parameters = {});

    void reset();
    [[nodiscard]] HybridControlOutput update(
        FlightCommand command,
        const Quaternion& estimated_attitude,
        const ImuSample& imu,
        const AltitudeSample& altitude,
        const AirspeedSample& airspeed,
        const NavigationSample& navigation,
        double dt_seconds);

    [[nodiscard]] const TransitionManager& transition_manager() const { return transition_manager_; }

private:
    HybridVehicleParameters vehicle_{};
    HybridControllerParameters parameters_{};
    FlightController hover_controller_{};
    FixedWingController fixed_wing_controller_{};
    TransitionManager transition_manager_{};
    Vec3 hover_velocity_integral_world_m_{};
    FlightMode previous_mode_{FlightMode::Disarmed};
    double vertical_mode_elapsed_s_{0.0};
    double hover_heading_target_rad_{0.0};
    bool hover_heading_initialized_{false};
    bool abort_hover_integrators_reset_{false};
};


enum class HybridScenario {
    Nominal,
    Crosswind,
    MotorDegradation,
    AirspeedFailure,
    Combined,
};

[[nodiscard]] std::string hybrid_scenario_name(HybridScenario scenario);
[[nodiscard]] HybridScenario parse_hybrid_scenario(const std::string& name);

struct HybridMissionOptions {
    SimulationParameters simulation{0.002, 35.0, 12.0, 42};
    std::filesystem::path csv_path{};
    bool randomize_model{false};
};

struct HybridMissionMetrics {
    bool finite{true};
    bool safe{true};
    bool reached_fixed_wing{false};
    bool returned_to_hover{false};
    bool aborted{false};
    bool abort_recovery_complete{false};
    AbortReason abort_reason{AbortReason::None};
    double abort_trigger_time_s{-1.0};
    double fixed_wing_entry_time_s{-1.0};
    double hover_return_time_s{-1.0};
    double min_altitude_m{1e9};
    double max_altitude_m{-1e9};
    double max_abs_roll_deg{0.0};
    double max_abs_pitch_deg{0.0};
    double max_airspeed_m_s{0.0};
    double min_fixed_wing_airspeed_m_s{1e9};
    double final_altitude_m{0.0};
    double final_airspeed_m_s{0.0};
    double final_horizontal_speed_m_s{0.0};
    double final_commanded_tilt_deg{0.0};
    double final_max_actual_tilt_deg{0.0};
    double final_roll_deg{0.0};
    double final_pitch_deg{0.0};
    FlightMode final_mode{FlightMode::Disarmed};
    std::uint64_t seed{0};
};

[[nodiscard]] HybridMissionMetrics run_hybrid_mission(
    HybridScenario scenario,
    const HybridMissionOptions& options = {});

[[nodiscard]] bool hybrid_mission_passed(
    HybridScenario scenario,
    const HybridMissionMetrics& metrics,
    double target_altitude_m = 12.0);

}  // namespace ayex
