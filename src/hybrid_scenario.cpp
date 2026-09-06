#include "ayex/hybrid.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <stdexcept>

namespace ayex {
namespace {

[[nodiscard]] bool finite_vec(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

[[nodiscard]] bool finite_state(const VehicleState& state) {
    return finite_vec(state.position_world_m) &&
           finite_vec(state.velocity_world_m_s) &&
           finite_vec(state.angular_velocity_body_rad_s) &&
           std::isfinite(state.attitude_body_to_world.w) &&
           std::isfinite(state.attitude_body_to_world.x) &&
           std::isfinite(state.attitude_body_to_world.y) &&
           std::isfinite(state.attitude_body_to_world.z);
}

[[nodiscard]] EnvironmentInput hybrid_environment(HybridScenario scenario, double time_s) {
    EnvironmentInput environment{};
    if ((scenario == HybridScenario::Crosswind || scenario == HybridScenario::Combined) &&
        time_s >= 5.0 && time_s < 22.0) {
        const double ramp_in = clamp((time_s - 5.0)/1.0, 0.0, 1.0);
        const double ramp_out = clamp((22.0 - time_s)/1.0, 0.0, 1.0);
        const double ramp = std::min(ramp_in, ramp_out);
        environment.wind_velocity_world_m_s = ramp*Vec3{0.5, 3.2, 0.25};
    }
    if (scenario == HybridScenario::Combined && time_s >= 10.0 && time_s < 10.22) {
        environment.external_torque_body_n_m = {0.16, -0.10, 0.08};
    }
    return environment;
}

void write_csv_header(std::ofstream& csv) {
    csv << "time_s,mode,abort_reason,pos_x_m,pos_y_m,altitude_m,"
           "vel_x_m_s,vel_y_m_s,vel_z_m_s,true_airspeed_m_s,measured_airspeed_m_s,"
           "true_roll_deg,true_pitch_deg,true_yaw_deg,est_roll_deg,est_pitch_deg,est_yaw_deg,"
           "angle_of_attack_deg,lift_n,drag_n,tilt_schedule_deg,hover_authority,fixed_authority,"
           "left_thrust_n,right_thrust_n,left_tilt_deg,right_tilt_deg,"
           "aileron_deg,elevator_deg,rudder_deg,hover_roll_target_deg,"
           "hover_pitch_target_deg,event\n";
}

}  // namespace

std::string hybrid_scenario_name(HybridScenario scenario) {
    switch (scenario) {
        case HybridScenario::Nominal: return "nominal";
        case HybridScenario::Crosswind: return "crosswind";
        case HybridScenario::MotorDegradation: return "motor_degradation";
        case HybridScenario::AirspeedFailure: return "airspeed_failure";
        case HybridScenario::Combined: return "combined";
    }
    return "unknown";
}

HybridScenario parse_hybrid_scenario(const std::string& name) {
    if (name == "nominal") return HybridScenario::Nominal;
    if (name == "crosswind") return HybridScenario::Crosswind;
    if (name == "motor_degradation") return HybridScenario::MotorDegradation;
    if (name == "airspeed_failure") return HybridScenario::AirspeedFailure;
    if (name == "combined") return HybridScenario::Combined;
    throw std::invalid_argument("Unknown hybrid scenario: " + name);
}

HybridMissionMetrics run_hybrid_mission(
    HybridScenario scenario,
    const HybridMissionOptions& options) {
    HybridVehicleParameters nominal_vehicle{};
    // The v0.1 hover model used strong linear damping as a stand-in for all drag.
    // The hybrid model calculates wing/fuselage aerodynamic drag explicitly, so
    // only a small residual body drag remains here.
    nominal_vehicle.body.linear_drag_body_n_per_m_s = {0.06, 0.18, 0.22};
    HybridVehicleParameters actual_vehicle = nominal_vehicle;
    SensorParameters sensor_parameters{};
    AirspeedSensorParameters airspeed_parameters{};
    NavigationSensorParameters navigation_parameters{};
    ActuatorFaults faults{};
    VehicleState initial{};
    initial.position_world_m = {0.0, 0.0, options.simulation.target_altitude_m};
    initial.attitude_body_to_world = Quaternion::from_euler(
        2.0*kDegToRad,
        -1.5*kDegToRad,
        0.0);
    initial.angular_velocity_body_rad_s = {
        1.0*kDegToRad,
        -0.8*kDegToRad,
        0.4*kDegToRad};

    if (scenario == HybridScenario::MotorDegradation || scenario == HybridScenario::Combined) {
        faults.right_motor_efficiency = 0.91;
    }

    if (options.randomize_model) {
        std::mt19937_64 random(options.simulation.seed);
        const auto uniform = [&random](double low, double high) {
            return std::uniform_real_distribution<double>(low, high)(random);
        };
        const auto normal = [&random](double mean, double deviation) {
            return std::normal_distribution<double>(mean, deviation)(random);
        };

        actual_vehicle.body.mass_kg *= uniform(0.93, 1.07);
        actual_vehicle.body.inertia_kg_m2.x *= uniform(0.88, 1.12);
        actual_vehicle.body.inertia_kg_m2.y *= uniform(0.88, 1.12);
        actual_vehicle.body.inertia_kg_m2.z *= uniform(0.88, 1.12);
        actual_vehicle.body.rotor_arm_m *= uniform(0.98, 1.02);
        actual_vehicle.body.rotor_height_above_cg_m *= uniform(0.92, 1.08);
        actual_vehicle.body.motor_time_constant_s *= uniform(0.82, 1.18);
        actual_vehicle.body.servo_time_constant_s *= uniform(0.82, 1.20);
        actual_vehicle.aero.wing_area_m2 *= uniform(0.96, 1.04);
        actual_vehicle.aero.lift_coefficient_zero *= uniform(0.90, 1.10);
        actual_vehicle.aero.lift_curve_slope_per_rad *= uniform(0.92, 1.08);
        actual_vehicle.aero.drag_coefficient_zero *= uniform(0.85, 1.18);
        actual_vehicle.aero.pitch_moment_zero += normal(0.0, 0.004);
        actual_vehicle.surface_time_constant_s *= uniform(0.82, 1.22);

        sensor_parameters.gyro_bias_rad_s = {
            normal(0.0, 0.12*kDegToRad),
            normal(0.0, 0.12*kDegToRad),
            normal(0.0, 0.10*kDegToRad)};
        sensor_parameters.gyro_noise_std_rad_s *= uniform(0.8, 1.3);
        sensor_parameters.accel_noise_std_m_s2 *= uniform(0.8, 1.3);
        airspeed_parameters.bias_m_s = normal(0.0, 0.08);
        airspeed_parameters.noise_std_m_s *= uniform(0.8, 1.4);
        navigation_parameters.velocity_bias_m_s = {
            normal(0.0, 0.035),
            normal(0.0, 0.035),
            normal(0.0, 0.015)};
        navigation_parameters.horizontal_velocity_noise_std_m_s *= uniform(0.8, 1.4);
        navigation_parameters.vertical_velocity_noise_std_m_s *= uniform(0.8, 1.4);

        initial.attitude_body_to_world = Quaternion::from_euler(
            uniform(-4.0, 4.0)*kDegToRad,
            uniform(-3.0, 3.0)*kDegToRad,
            uniform(-1.0, 1.0)*kDegToRad);
        faults.left_motor_efficiency *= uniform(0.98, 1.02);
        faults.right_motor_efficiency *= uniform(0.98, 1.02);
    }

    HybridTiltrotorSim simulator(actual_vehicle);
    simulator.reset(initial);
    simulator.set_faults(faults);
    VirtualSensors sensors(
        sensor_parameters,
        options.simulation.seed ^ 0x243F6A8885A308D3ULL);
    VirtualAirspeedSensor airspeed_sensor(
        airspeed_parameters,
        options.simulation.seed ^ 0x13198A2E03707344ULL);
    VirtualNavigationSensor navigation_sensor(
        navigation_parameters,
        options.simulation.seed ^ 0xA4093822299F31D0ULL);
    EstimatorParameters hybrid_estimator_parameters{};
    hybrid_estimator_parameters.accelerometer_kp = 0.42;
    hybrid_estimator_parameters.accelerometer_ki = 0.004;
    hybrid_estimator_parameters.accel_gate_min_g = 0.90;
    hybrid_estimator_parameters.accel_gate_max_g = 1.10;
    hybrid_estimator_parameters.innovation_gate_rad = 6.0*kDegToRad;
    hybrid_estimator_parameters.integral_correction_limit_rad_s = 0.5*kDegToRad;
    AttitudeEstimator estimator(hybrid_estimator_parameters);

    // Real flight controllers estimate stationary gyro bias before arming.
    // Reproduce that pre-flight step with the exact same virtual IMU used by
    // the mission instead of giving the estimator privileged simulator truth.
    Vec3 gyro_calibration_sum{};
    VehicleState calibration_state{};
    calibration_state.attitude_body_to_world = Quaternion::identity();
    constexpr std::uint64_t gyro_calibration_samples = 1000U;
    for (std::uint64_t sample_index = 0;
         sample_index < gyro_calibration_samples;
         ++sample_index) {
        gyro_calibration_sum += sensors.sample_imu(calibration_state).gyro_rad_s;
    }
    estimator.set_gyro_bias(
        gyro_calibration_sum/static_cast<double>(gyro_calibration_samples));

    HybridControllerParameters hybrid_controller_parameters{};
    hybrid_controller_parameters.target_altitude_m = options.simulation.target_altitude_m;
    HybridFlightController controller(
        nominal_vehicle,
        {},
        {},
        {},
        hybrid_controller_parameters);

    std::ofstream csv;
    if (!options.csv_path.empty()) {
        const auto parent = options.csv_path.parent_path();
        if (!parent.empty()) std::filesystem::create_directories(parent);
        csv.open(options.csv_path);
        if (!csv) throw std::runtime_error("Could not open CSV: " + options.csv_path.string());
        csv << std::fixed << std::setprecision(8);
        write_csv_header(csv);
    }

    HybridMissionMetrics metrics{};
    metrics.seed = options.simulation.seed;
    const double dt = options.simulation.dt_seconds;
    const auto steps = static_cast<std::uint64_t>(
        std::ceil(options.simulation.duration_seconds/dt));
    HybridControlOutput control{};
    bool forward_requested = false;
    bool back_requested = false;
    double fixed_wing_entered_at_s = -1.0;
    double returned_hover_at_s = -1.0;
    double abort_started_at_s = -1.0;

    for (std::uint64_t step = 0; step < steps; ++step) {
        const double time_s = static_cast<double>(step)*dt;
        const EnvironmentInput environment = hybrid_environment(scenario, time_s);
        const ImuSample imu = sensors.sample_imu(simulator.state());
        const AltitudeSample altitude = sensors.sample_altitude(simulator.state());
        const bool low_dynamic_hover =
            (control.transition.mode == FlightMode::Disarmed ||
             control.transition.mode == FlightMode::Hover) &&
            simulator.air_data().true_airspeed_m_s < 0.25;
        estimator.update(imu, dt, low_dynamic_hover ? 1.0 : 0.0);

        bool airspeed_valid = true;
        if (scenario == HybridScenario::AirspeedFailure &&
            control.transition.mode == FlightMode::TransitionForward && time_s >= 4.0) {
            airspeed_valid = false;
        }
        const AirspeedSample airspeed = airspeed_sensor.sample(
            simulator.air_data(), airspeed_valid, 0.0);
        const NavigationSample navigation = navigation_sensor.sample(
            simulator.state(), true, 0.0);

        FlightCommand command = FlightCommand::None;
        if (step == 0U) command = FlightCommand::Arm;
        if (!forward_requested && time_s >= 2.0 &&
            control.transition.mode == FlightMode::Hover) {
            command = FlightCommand::TransitionForward;
            forward_requested = true;
        }
        if (!back_requested && fixed_wing_entered_at_s >= 0.0 &&
            time_s - fixed_wing_entered_at_s >= 5.0) {
            command = FlightCommand::TransitionBack;
            back_requested = true;
        }

        control = controller.update(
            command,
            estimator.attitude(),
            imu,
            altitude,
            airspeed,
            navigation,
            dt);
        simulator.step(control.actuators, environment, dt);

        if (control.transition.mode == FlightMode::FixedWing &&
            fixed_wing_entered_at_s < 0.0) {
            fixed_wing_entered_at_s = time_s;
            metrics.fixed_wing_entry_time_s = time_s;
            metrics.reached_fixed_wing = true;
        }
        if (back_requested && control.transition.mode == FlightMode::Hover &&
            returned_hover_at_s < 0.0) {
            returned_hover_at_s = time_s;
            metrics.hover_return_time_s = time_s;
            metrics.returned_to_hover = true;
        }
        if (control.transition.mode == FlightMode::Abort) {
            metrics.aborted = true;
            metrics.abort_reason = control.transition.abort_reason;
            if (abort_started_at_s < 0.0) {
                abort_started_at_s = time_s;
                metrics.abort_trigger_time_s = time_s;
            }
        }

        const Vec3 true_euler = simulator.state().attitude_body_to_world.to_euler();
        const Vec3 estimated_euler = estimator.attitude().to_euler();
        const double roll_deg = true_euler.x*kRadToDeg;
        const double pitch_deg = true_euler.y*kRadToDeg;
        const double altitude_true = simulator.state().position_world_m.z;
        const double true_airspeed = simulator.air_data().true_airspeed_m_s;

        metrics.min_altitude_m = std::min(metrics.min_altitude_m, altitude_true);
        metrics.max_altitude_m = std::max(metrics.max_altitude_m, altitude_true);
        metrics.max_abs_roll_deg = std::max(metrics.max_abs_roll_deg, std::abs(roll_deg));
        metrics.max_abs_pitch_deg = std::max(metrics.max_abs_pitch_deg, std::abs(pitch_deg));
        metrics.max_airspeed_m_s = std::max(metrics.max_airspeed_m_s, true_airspeed);
        if (control.transition.mode == FlightMode::FixedWing) {
            metrics.min_fixed_wing_airspeed_m_s = std::min(
                metrics.min_fixed_wing_airspeed_m_s,
                true_airspeed);
        }

        if (csv && step % 5U == 0U) {
            const auto& state = simulator.state();
            const auto& actuators = simulator.actuators();
            const auto& air_data = simulator.air_data();
            csv << time_s << ','
                << flight_mode_name(control.transition.mode) << ','
                << abort_reason_name(control.transition.abort_reason) << ','
                << state.position_world_m.x << ','
                << state.position_world_m.y << ','
                << state.position_world_m.z << ','
                << state.velocity_world_m_s.x << ','
                << state.velocity_world_m_s.y << ','
                << state.velocity_world_m_s.z << ','
                << air_data.true_airspeed_m_s << ','
                << airspeed.true_airspeed_m_s << ','
                << roll_deg << ','
                << pitch_deg << ','
                << true_euler.z*kRadToDeg << ','
                << estimated_euler.x*kRadToDeg << ','
                << estimated_euler.y*kRadToDeg << ','
                << estimated_euler.z*kRadToDeg << ','
                << air_data.angle_of_attack_rad*kRadToDeg << ','
                << air_data.lift_n << ','
                << air_data.drag_n << ','
                << control.transition.commanded_tilt_rad*kRadToDeg << ','
                << control.transition.hover_authority << ','
                << control.transition.fixed_wing_authority << ','
                << actuators.left_thrust_n << ','
                << actuators.right_thrust_n << ','
                << actuators.left_tilt_rad*kRadToDeg << ','
                << actuators.right_tilt_rad*kRadToDeg << ','
                << actuators.surfaces.aileron_rad*kRadToDeg << ','
                << actuators.surfaces.elevator_rad*kRadToDeg << ','
                << actuators.surfaces.rudder_rad*kRadToDeg << ','
                << control.hover_roll_target_rad*kRadToDeg << ','
                << control.hover_pitch_target_rad*kRadToDeg << ','
                << transition_event_kind_name(control.transition.event.kind) << '\n';
        }

        if (!finite_state(simulator.state()) || !std::isfinite(true_airspeed)) {
            metrics.finite = false;
            metrics.safe = false;
            break;
        }
        if (altitude_true < 4.0 || altitude_true > 25.0 ||
            std::abs(roll_deg) > 65.0 || std::abs(pitch_deg) > 55.0) {
            metrics.safe = false;
        }

        if (abort_started_at_s >= 0.0 && time_s - abort_started_at_s >= 6.0) break;
        if (returned_hover_at_s >= 0.0 && time_s - returned_hover_at_s >= 4.0) break;
    }

    const Vec3 final_euler = simulator.state().attitude_body_to_world.to_euler();
    metrics.final_altitude_m = simulator.state().position_world_m.z;
    metrics.final_airspeed_m_s = simulator.air_data().true_airspeed_m_s;
    metrics.final_horizontal_speed_m_s = std::hypot(
        simulator.state().velocity_world_m_s.x,
        simulator.state().velocity_world_m_s.y);
    metrics.final_commanded_tilt_deg = control.transition.commanded_tilt_rad*kRadToDeg;
    metrics.final_max_actual_tilt_deg = std::max(
        std::abs(simulator.actuators().left_tilt_rad),
        std::abs(simulator.actuators().right_tilt_rad))*kRadToDeg;
    metrics.final_roll_deg = final_euler.x*kRadToDeg;
    metrics.final_pitch_deg = final_euler.y*kRadToDeg;
    metrics.final_mode = control.transition.mode;
    metrics.abort_recovery_complete = metrics.aborted && metrics.safe &&
        std::abs(metrics.final_commanded_tilt_deg) <= 2.0 &&
        metrics.final_max_actual_tilt_deg <= 3.0 &&
        metrics.final_horizontal_speed_m_s <= 0.50 &&
        std::abs(metrics.final_altitude_m - options.simulation.target_altitude_m) <= 0.75 &&
        std::abs(metrics.final_roll_deg) <= 8.0 &&
        std::abs(metrics.final_pitch_deg) <= 8.0;
    if (!metrics.reached_fixed_wing) {
        metrics.min_fixed_wing_airspeed_m_s = 0.0;
    }
    return metrics;
}

bool hybrid_mission_passed(
    HybridScenario scenario,
    const HybridMissionMetrics& metrics,
    double target_altitude_m) {
    if (scenario == HybridScenario::AirspeedFailure) {
        return metrics.finite && metrics.safe && metrics.aborted &&
            metrics.abort_reason == AbortReason::AirspeedInvalid &&
            metrics.abort_recovery_complete &&
            metrics.max_abs_roll_deg <= 20.0 &&
            metrics.max_abs_pitch_deg <= 25.0;
    }
    return metrics.finite && metrics.safe && metrics.reached_fixed_wing &&
        metrics.returned_to_hover && !metrics.aborted &&
        metrics.final_mode == FlightMode::Hover &&
        metrics.min_fixed_wing_airspeed_m_s > 10.0 &&
        metrics.max_abs_roll_deg <= 35.0 &&
        metrics.max_abs_pitch_deg <= 35.0 &&
        metrics.final_horizontal_speed_m_s <= 0.50 &&
        std::abs(metrics.final_altitude_m - target_altitude_m) <= 0.75;
}

}  // namespace ayex
