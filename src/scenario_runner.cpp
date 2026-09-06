#include "ayex/flightos.hpp"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <random>
#include <stdexcept>

namespace ayex {
namespace {

[[nodiscard]] EnvironmentInput environment_for(Scenario scenario, double time_s, double disturbance_scale) {
    EnvironmentInput environment{};
    if ((scenario == Scenario::Gust || scenario == Scenario::Combined) &&
        time_s >= 4.0 && time_s < 5.2) {
        environment.wind_velocity_world_m_s = disturbance_scale*Vec3{6.0, -3.5, 0.6};
    }
    if (scenario == Scenario::Combined && time_s >= 7.0 && time_s < 7.20) {
        environment.external_torque_body_n_m = disturbance_scale*Vec3{0.28, -0.18, 0.10};
    }
    return environment;
}

[[nodiscard]] ActuatorFaults faults_for(Scenario scenario) {
    ActuatorFaults faults{};
    if (scenario == Scenario::MotorMismatch || scenario == Scenario::Combined) {
        faults.right_motor_efficiency = 0.88;
    }
    return faults;
}

[[nodiscard]] bool finite_state(const VehicleState& state) {
    const auto finite_vec = [](const Vec3& v) {
        return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
    };
    return finite_vec(state.position_world_m) &&
           finite_vec(state.velocity_world_m_s) &&
           finite_vec(state.angular_velocity_body_rad_s) &&
           std::isfinite(state.attitude_body_to_world.w) &&
           std::isfinite(state.attitude_body_to_world.x) &&
           std::isfinite(state.attitude_body_to_world.y) &&
           std::isfinite(state.attitude_body_to_world.z);
}

void write_csv_header(std::ofstream& csv) {
    csv << "time_s,pos_x_m,pos_y_m,altitude_m,vel_x_m_s,vel_y_m_s,vel_z_m_s,"
           "true_roll_deg,true_pitch_deg,true_yaw_deg,"
           "est_roll_deg,est_pitch_deg,est_yaw_deg,"
           "gyro_x_deg_s,gyro_y_deg_s,gyro_z_deg_s,"
           "left_thrust_n,right_thrust_n,left_tilt_deg,right_tilt_deg,"
           "cmd_left_thrust_n,cmd_right_thrust_n,cmd_left_tilt_deg,cmd_right_tilt_deg,"
           "wind_x_m_s,wind_y_m_s,wind_z_m_s,altitude_sensor_m\n";
}

}  // namespace

std::string scenario_name(Scenario scenario) {
    switch (scenario) {
        case Scenario::Nominal: return "nominal";
        case Scenario::Gust: return "gust";
        case Scenario::MotorMismatch: return "motor_mismatch";
        case Scenario::Combined: return "combined";
    }
    return "unknown";
}

Scenario parse_scenario(const std::string& name) {
    if (name == "nominal") return Scenario::Nominal;
    if (name == "gust") return Scenario::Gust;
    if (name == "motor_mismatch") return Scenario::MotorMismatch;
    if (name == "combined") return Scenario::Combined;
    throw std::invalid_argument("Unknown scenario: " + name);
}

SimulationMetrics run_scenario(Scenario scenario, const ScenarioRunOptions& options) {
    const VehicleParameters nominal_vehicle{};
    VehicleParameters actual_vehicle = nominal_vehicle;
    SensorParameters sensor_parameters{};
    VehicleState initial{};
    initial.position_world_m = {0.0, 0.0, 1.20};
    initial.attitude_body_to_world = Quaternion::from_euler(
        8.0*kDegToRad, -6.0*kDegToRad, 0.0);
    initial.angular_velocity_body_rad_s = {
        4.0*kDegToRad, -3.0*kDegToRad, 1.0*kDegToRad};
    ActuatorFaults faults = faults_for(scenario);
    double disturbance_scale = 1.0;

    if (options.randomize_model) {
        std::mt19937_64 rng(options.simulation.seed);
        const auto uniform = [&rng](double low, double high) {
            return std::uniform_real_distribution<double>(low, high)(rng);
        };
        const auto normal = [&rng](double mean, double stddev) {
            return std::normal_distribution<double>(mean, stddev)(rng);
        };

        actual_vehicle.mass_kg *= uniform(0.90, 1.10);
        actual_vehicle.inertia_kg_m2.x *= uniform(0.85, 1.15);
        actual_vehicle.inertia_kg_m2.y *= uniform(0.85, 1.15);
        actual_vehicle.inertia_kg_m2.z *= uniform(0.85, 1.15);
        actual_vehicle.rotor_arm_m *= uniform(0.98, 1.02);
        actual_vehicle.rotor_height_above_cg_m *= uniform(0.92, 1.08);
        actual_vehicle.motor_time_constant_s *= uniform(0.80, 1.20);
        actual_vehicle.servo_time_constant_s *= uniform(0.80, 1.20);
        actual_vehicle.linear_drag_body_n_per_m_s.x *= uniform(0.75, 1.25);
        actual_vehicle.linear_drag_body_n_per_m_s.y *= uniform(0.75, 1.25);
        actual_vehicle.linear_drag_body_n_per_m_s.z *= uniform(0.75, 1.25);

        sensor_parameters.gyro_bias_rad_s = {
            normal(0.0, 0.25*kDegToRad),
            normal(0.0, 0.25*kDegToRad),
            normal(0.0, 0.20*kDegToRad)};
        sensor_parameters.gyro_noise_std_rad_s *= uniform(0.8, 1.4);
        sensor_parameters.accel_noise_std_m_s2 *= uniform(0.8, 1.4);
        sensor_parameters.altitude_noise_std_m *= uniform(0.8, 1.5);

        initial.position_world_m.z = uniform(1.05, 1.35);
        initial.attitude_body_to_world = Quaternion::from_euler(
            uniform(-12.0, 12.0)*kDegToRad,
            uniform(-10.0, 10.0)*kDegToRad,
            0.0);
        initial.angular_velocity_body_rad_s = {
            uniform(-8.0, 8.0)*kDegToRad,
            uniform(-8.0, 8.0)*kDegToRad,
            uniform(-4.0, 4.0)*kDegToRad};

        faults.left_motor_efficiency *= uniform(0.97, 1.03);
        faults.right_motor_efficiency *= uniform(0.97, 1.03);
        disturbance_scale = uniform(0.80, 1.20);
    }

    TiltrotorSim simulator(actual_vehicle);
    simulator.reset(initial);
    simulator.set_faults(faults);

    VirtualSensors sensors(sensor_parameters, options.simulation.seed ^ 0x9E3779B97F4A7C15ULL);
    AttitudeEstimator estimator{};
    FlightController controller(nominal_vehicle, {});
    AttitudeSetpoint setpoint{};
    setpoint.attitude_body_to_world = Quaternion::identity();
    setpoint.altitude_m = options.simulation.target_altitude_m;

    std::ofstream csv;
    if (!options.csv_path.empty()) {
        const auto parent = options.csv_path.parent_path();
        if (!parent.empty()) {
            std::filesystem::create_directories(parent);
        }
        csv.open(options.csv_path);
        if (!csv) {
            throw std::runtime_error("Could not open CSV: " + options.csv_path.string());
        }
        csv << std::fixed << std::setprecision(8);
        write_csv_header(csv);
    }

    SimulationMetrics metrics{};
    metrics.seed = options.simulation.seed;
    double attitude_sq_sum = 0.0;
    double altitude_sq_sum = 0.0;
    std::uint64_t metric_samples = 0;
    const double dt = options.simulation.dt_seconds;
    const auto steps = static_cast<std::uint64_t>(
        std::ceil(options.simulation.duration_seconds/dt));

    for (std::uint64_t step = 0; step < steps; ++step) {
        const double time_s = static_cast<double>(step)*dt;
        const ImuSample imu = sensors.sample_imu(simulator.state());
        const AltitudeSample altitude = sensors.sample_altitude(simulator.state());
        estimator.update(imu, dt);
        const ControlOutput control = controller.update(
            setpoint, estimator.attitude(), imu, altitude, dt);
        const EnvironmentInput environment = environment_for(scenario, time_s, disturbance_scale);
        simulator.step(control.actuators, environment, dt);

        const Vec3 true_euler = simulator.state().attitude_body_to_world.to_euler();
        const Vec3 est_euler = estimator.attitude().to_euler();
        const double roll_deg = true_euler.x*kRadToDeg;
        const double pitch_deg = true_euler.y*kRadToDeg;
        const double yaw_deg = true_euler.z*kRadToDeg;

        metrics.max_abs_roll_deg = std::max(metrics.max_abs_roll_deg, std::abs(roll_deg));
        metrics.max_abs_pitch_deg = std::max(metrics.max_abs_pitch_deg, std::abs(pitch_deg));
        if (time_s >= 2.0) {
            attitude_sq_sum += roll_deg*roll_deg + pitch_deg*pitch_deg;
            const double altitude_error =
                simulator.state().position_world_m.z - options.simulation.target_altitude_m;
            altitude_sq_sum += altitude_error*altitude_error;
            ++metric_samples;
        }

        if (csv && step % 5U == 0U) {
            const ActuatorState& a = simulator.actuators();
            csv << time_s << ','
                << simulator.state().position_world_m.x << ','
                << simulator.state().position_world_m.y << ','
                << simulator.state().position_world_m.z << ','
                << simulator.state().velocity_world_m_s.x << ','
                << simulator.state().velocity_world_m_s.y << ','
                << simulator.state().velocity_world_m_s.z << ','
                << roll_deg << ',' << pitch_deg << ',' << yaw_deg << ','
                << est_euler.x*kRadToDeg << ','
                << est_euler.y*kRadToDeg << ','
                << est_euler.z*kRadToDeg << ','
                << imu.gyro_rad_s.x*kRadToDeg << ','
                << imu.gyro_rad_s.y*kRadToDeg << ','
                << imu.gyro_rad_s.z*kRadToDeg << ','
                << a.left_thrust_n << ',' << a.right_thrust_n << ','
                << a.left_tilt_rad*kRadToDeg << ','
                << a.right_tilt_rad*kRadToDeg << ','
                << control.actuators.left_thrust_n << ','
                << control.actuators.right_thrust_n << ','
                << control.actuators.left_tilt_rad*kRadToDeg << ','
                << control.actuators.right_tilt_rad*kRadToDeg << ','
                << environment.wind_velocity_world_m_s.x << ','
                << environment.wind_velocity_world_m_s.y << ','
                << environment.wind_velocity_world_m_s.z << ','
                << altitude.altitude_m << '\n';
        }

        if (!finite_state(simulator.state())) {
            metrics.finite = false;
            metrics.safe = false;
            break;
        }
        if (std::abs(roll_deg) > 70.0 || std::abs(pitch_deg) > 70.0 ||
            simulator.state().position_world_m.z > 5.0 ||
            simulator.state().position_world_m.z < 0.05) {
            metrics.safe = false;
        }
    }

    const Vec3 final_euler = simulator.state().attitude_body_to_world.to_euler();
    metrics.final_roll_deg = final_euler.x*kRadToDeg;
    metrics.final_pitch_deg = final_euler.y*kRadToDeg;
    metrics.final_yaw_deg = final_euler.z*kRadToDeg;
    metrics.final_altitude_m = simulator.state().position_world_m.z;
    metrics.final_altitude_error_m =
        metrics.final_altitude_m - options.simulation.target_altitude_m;
    if (metric_samples > 0U) {
        metrics.attitude_rms_deg = std::sqrt(attitude_sq_sum/static_cast<double>(metric_samples));
        metrics.altitude_rms_m = std::sqrt(altitude_sq_sum/static_cast<double>(metric_samples));
    } else {
        metrics.attitude_rms_deg = std::numeric_limits<double>::infinity();
        metrics.altitude_rms_m = std::numeric_limits<double>::infinity();
    }
    return metrics;
}

}  // namespace ayex
