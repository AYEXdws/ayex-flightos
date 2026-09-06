#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <random>
#include <string>

namespace ayex {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kGravity = 9.80665;

template <typename T>
[[nodiscard]] constexpr T clamp(T value, T low, T high) {
    return std::max(low, std::min(value, high));
}

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3() = default;
    constexpr Vec3(double x_value, double y_value, double z_value)
        : x(x_value), y(y_value), z(z_value) {}

    constexpr Vec3& operator+=(const Vec3& other) {
        x += other.x; y += other.y; z += other.z; return *this;
    }
    constexpr Vec3& operator-=(const Vec3& other) {
        x -= other.x; y -= other.y; z -= other.z; return *this;
    }
    constexpr Vec3& operator*=(double scalar) {
        x *= scalar; y *= scalar; z *= scalar; return *this;
    }
    constexpr Vec3& operator/=(double scalar) {
        x /= scalar; y /= scalar; z /= scalar; return *this;
    }

    [[nodiscard]] constexpr double squared_norm() const { return x*x + y*y + z*z; }
    [[nodiscard]] double norm() const { return std::sqrt(squared_norm()); }
    [[nodiscard]] Vec3 normalized(double epsilon = 1e-12) const {
        const double n = norm();
        return n < epsilon ? Vec3{} : Vec3{x/n, y/n, z/n};
    }

    [[nodiscard]] static constexpr double dot(const Vec3& a, const Vec3& b) {
        return a.x*b.x + a.y*b.y + a.z*b.z;
    }
    [[nodiscard]] static constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
        return {a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x};
    }
};

[[nodiscard]] constexpr inline Vec3 operator+(Vec3 a, const Vec3& b) { return a += b; }
[[nodiscard]] constexpr inline Vec3 operator-(Vec3 a, const Vec3& b) { return a -= b; }
[[nodiscard]] constexpr inline Vec3 operator-(const Vec3& a) { return {-a.x, -a.y, -a.z}; }
[[nodiscard]] constexpr inline Vec3 operator*(Vec3 a, double s) { return a *= s; }
[[nodiscard]] constexpr inline Vec3 operator*(double s, Vec3 a) { return a *= s; }
[[nodiscard]] constexpr inline Vec3 operator/(Vec3 a, double s) { return a /= s; }

struct Quaternion {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Quaternion() = default;
    constexpr Quaternion(double wv, double xv, double yv, double zv)
        : w(wv), x(xv), y(yv), z(zv) {}

    [[nodiscard]] static Quaternion identity() { return {}; }
    [[nodiscard]] static Quaternion from_axis_angle(const Vec3& axis, double angle_rad);
    [[nodiscard]] static Quaternion from_euler(double roll_rad, double pitch_rad, double yaw_rad);
    [[nodiscard]] static Quaternion from_two_vectors(Vec3 from, Vec3 to);

    [[nodiscard]] double squared_norm() const { return w*w + x*x + y*y + z*z; }
    [[nodiscard]] double norm() const { return std::sqrt(squared_norm()); }
    [[nodiscard]] Quaternion normalized() const;
    void normalize_in_place();
    [[nodiscard]] constexpr Quaternion conjugate() const { return {w, -x, -y, -z}; }
    [[nodiscard]] Quaternion inverse() const;
    [[nodiscard]] constexpr Quaternion operator*(const Quaternion& rhs) const {
        return {
            w*rhs.w - x*rhs.x - y*rhs.y - z*rhs.z,
            w*rhs.x + x*rhs.w + y*rhs.z - z*rhs.y,
            w*rhs.y - x*rhs.z + y*rhs.w + z*rhs.x,
            w*rhs.z + x*rhs.y - y*rhs.x + z*rhs.w,
        };
    }
    [[nodiscard]] Vec3 rotate(const Vec3& vector) const;
    [[nodiscard]] Vec3 inverse_rotate(const Vec3& vector) const;
    void integrate_body_rate(const Vec3& omega_rad_s, double dt_seconds);
    [[nodiscard]] Vec3 to_euler() const;
};

struct PidConfig {
    double kp{0.0};
    double ki{0.0};
    double kd{0.0};
    double integral_limit{0.0};
    double output_limit{0.0};
};

class Pid {
public:
    explicit Pid(PidConfig config = {}) : config_(config) {}
    void reset();
    // integration_scale lets a supervisory controller freeze or smoothly
    // reduce the integral while this loop has little/no actuator authority.
    // Proportional and derivative terms remain live so re-engagement is not
    // delayed by a stale derivative state.
    [[nodiscard]] double update(
        double error,
        double dt_seconds,
        double integration_scale = 1.0);
private:
    PidConfig config_{};
    double integral_{0.0};
    double previous_error_{0.0};
    bool initialized_{false};
};

struct VehicleParameters {
    double mass_kg{1.20};
    Vec3 inertia_kg_m2{0.036, 0.052, 0.075};
    double rotor_arm_m{0.38};
    double rotor_height_above_cg_m{0.10};
    double max_thrust_per_motor_n{14.0};
    double max_hover_tilt_rad{25.0 * kDegToRad};
    double motor_time_constant_s{0.045};
    double servo_time_constant_s{0.070};
    double max_servo_rate_rad_s{420.0 * kDegToRad};
    Vec3 linear_drag_body_n_per_m_s{0.55, 0.75, 0.90};
    Vec3 angular_damping_n_m_per_rad_s{0.035, 0.045, 0.055};
};

struct SensorParameters {
    Vec3 gyro_bias_rad_s{0.15*kDegToRad, -0.10*kDegToRad, 0.12*kDegToRad};
    double gyro_noise_std_rad_s{0.06*kDegToRad};
    double accel_noise_std_m_s2{0.035};
    double altitude_noise_std_m{0.008};
    double vertical_velocity_noise_std_m_s{0.015};
};

struct EstimatorParameters {
    double accelerometer_kp{1.35};
    double accelerometer_ki{0.025};
    double accel_gate_min_g{0.72};
    double accel_gate_max_g{1.28};
    double innovation_gate_rad{14.0*kDegToRad};
    double integral_correction_limit_rad_s{2.0*kDegToRad};
};

struct ControllerParameters {
    Vec3 attitude_proportional{5.2, 5.0, 3.2};
    Vec3 max_body_rate_rad_s{220.0*kDegToRad, 220.0*kDegToRad, 140.0*kDegToRad};
    PidConfig roll_rate_pid{0.25, 0.34, 0.0040, 1.60, 1.40};
    PidConfig pitch_rate_pid{0.29, 0.28, 0.0045, 1.40, 1.20};
    PidConfig yaw_rate_pid{0.18, 0.10, 0.0025, 1.20, 0.65};
    double altitude_kp_m_s2_per_m{4.2};
    double altitude_ki_m_s3_per_m{1.25};
    double altitude_integral_limit_m_s2{2.8};
    double vertical_velocity_kd_per_s{2.8};
    double max_vertical_accel_m_s2{5.0};
};

struct SimulationParameters {
    double dt_seconds{0.002};
    double duration_seconds{12.0};
    double target_altitude_m{1.50};
    std::uint64_t seed{42};
};

struct ImuSample { Vec3 gyro_rad_s{}; Vec3 accel_m_s2{}; };
struct AltitudeSample { double altitude_m{0.0}; double vertical_velocity_m_s{0.0}; };

struct VehicleState {
    // Right-handed FLU: x-forward, y-left, z-up. World axes match initial body axes.
    Vec3 position_world_m{};
    Vec3 velocity_world_m_s{};
    Quaternion attitude_body_to_world{};
    Vec3 angular_velocity_body_rad_s{};
    Vec3 linear_acceleration_world_m_s2{};
};

struct ActuatorCommand {
    double left_thrust_n{0.0};
    double right_thrust_n{0.0};
    double left_tilt_rad{0.0};
    double right_tilt_rad{0.0};
};
struct ActuatorState : ActuatorCommand {};
struct AttitudeSetpoint {
    Quaternion attitude_body_to_world{};
    double altitude_m{1.5};
    double vertical_velocity_m_s{0.0};
};
struct ControlOutput {
    Vec3 torque_body_n_m{};
    double collective_vertical_force_body_n{0.0};
    ActuatorCommand actuators{};
};

class AttitudeEstimator {
public:
    explicit AttitudeEstimator(EstimatorParameters parameters = {}) : parameters_(parameters) {}
    void reset();
    void set_gyro_bias(const Vec3& gyro_bias_rad_s) { gyro_bias_rad_s_ = gyro_bias_rad_s; }
    void initialize_from_accelerometer(const ImuSample& sample);
    void update(const ImuSample& sample, double dt_seconds, double accelerometer_correction_scale = 1.0);
    [[nodiscard]] const Quaternion& attitude() const { return attitude_; }
    [[nodiscard]] const Vec3& gyro_bias() const { return gyro_bias_rad_s_; }
    [[nodiscard]] bool initialized() const { return initialized_; }
private:
    EstimatorParameters parameters_{};
    Quaternion attitude_{};
    Vec3 gyro_bias_rad_s_{};
    Vec3 integral_correction_rad_s_{};
    bool initialized_{false};
};

class ControlAllocator {
public:
    explicit ControlAllocator(VehicleParameters vehicle = {}) : vehicle_(vehicle) {}
    [[nodiscard]] ActuatorCommand allocate(double vertical_force_body_n, const Vec3& torque_body_n_m) const;
private:
    VehicleParameters vehicle_{};
};

class FlightController {
public:
    FlightController(VehicleParameters vehicle = {}, ControllerParameters controller = {});
    void reset();
    [[nodiscard]] ControlOutput update(
        const AttitudeSetpoint& setpoint,
        const Quaternion& estimated_attitude,
        const ImuSample& imu,
        const AltitudeSample& altitude,
        double dt_seconds,
        double integration_scale = 1.0);
private:
    VehicleParameters vehicle_{};
    ControllerParameters controller_{};
    Pid roll_pid_{};
    Pid pitch_pid_{};
    Pid yaw_pid_{};
    ControlAllocator allocator_{};
    double altitude_integral_m_s2_{0.0};
};

struct EnvironmentInput {
    Vec3 wind_velocity_world_m_s{};
    Vec3 external_force_world_n{};
    Vec3 external_torque_body_n_m{};
};
struct ActuatorFaults {
    double left_motor_efficiency{1.0};
    double right_motor_efficiency{1.0};
    bool left_servo_stuck{false};
    bool right_servo_stuck{false};
};

class TiltrotorSim {
public:
    explicit TiltrotorSim(VehicleParameters parameters = {}) : parameters_(parameters) {}
    void reset(const VehicleState& initial_state = {});
    void set_faults(const ActuatorFaults& faults) { faults_ = faults; }
    void step(const ActuatorCommand& command, const EnvironmentInput& environment, double dt_seconds);
    [[nodiscard]] const VehicleState& state() const { return state_; }
    [[nodiscard]] const ActuatorState& actuators() const { return actuators_; }
private:
    [[nodiscard]] static double first_order(double current, double target, double tau, double dt);
    [[nodiscard]] double servo_step(double current, double target, bool stuck, double dt) const;
    VehicleParameters parameters_{};
    VehicleState state_{};
    ActuatorState actuators_{};
    ActuatorFaults faults_{};
};

class VirtualSensors {
public:
    VirtualSensors(SensorParameters parameters = {}, std::uint64_t seed = 42)
        : parameters_(parameters), random_(seed) {}
    [[nodiscard]] ImuSample sample_imu(const VehicleState& state);
    [[nodiscard]] AltitudeSample sample_altitude(const VehicleState& state);
private:
    [[nodiscard]] double gaussian(double standard_deviation);
    SensorParameters parameters_{};
    std::mt19937_64 random_{};
    std::normal_distribution<double> normal_{0.0, 1.0};
};

enum class Scenario { Nominal, Gust, MotorMismatch, Combined };
[[nodiscard]] std::string scenario_name(Scenario scenario);
[[nodiscard]] Scenario parse_scenario(const std::string& name);

struct ScenarioRunOptions {
    SimulationParameters simulation{};
    std::filesystem::path csv_path{};
    bool randomize_model{false};
};

struct SimulationMetrics {
    double max_abs_roll_deg{0.0};
    double max_abs_pitch_deg{0.0};
    double final_roll_deg{0.0};
    double final_pitch_deg{0.0};
    double final_yaw_deg{0.0};
    double final_altitude_m{0.0};
    double final_altitude_error_m{0.0};
    double attitude_rms_deg{0.0};
    double altitude_rms_m{0.0};
    bool finite{true};
    bool safe{true};
    std::uint64_t seed{0};
};

[[nodiscard]] SimulationMetrics run_scenario(Scenario scenario, const ScenarioRunOptions& options = {});

}  // namespace ayex
