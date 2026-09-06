#include "ayex/flightos.hpp"

#include <limits>

namespace ayex {
namespace {

[[nodiscard]] Vec3 component_multiply(const Vec3& a, const Vec3& b) {
    return {a.x*b.x, a.y*b.y, a.z*b.z};
}

[[nodiscard]] Vec3 inertia_multiply(const Vec3& inertia, const Vec3& value) {
    return component_multiply(inertia, value);
}

[[nodiscard]] Vec3 inertia_inverse_multiply(const Vec3& inertia, const Vec3& value) {
    return {value.x/inertia.x, value.y/inertia.y, value.z/inertia.z};
}

struct RotorVector {
    double forward_n{0.0};
    double upward_n{0.0};
};

void constrain_rotor(RotorVector& rotor, const VehicleParameters& vehicle) {
    rotor.upward_n = std::max(0.0, rotor.upward_n);
    const double max_forward = rotor.upward_n * std::tan(vehicle.max_hover_tilt_rad);
    rotor.forward_n = clamp(rotor.forward_n, -max_forward, max_forward);

    const double thrust = std::hypot(rotor.forward_n, rotor.upward_n);
    if (thrust > vehicle.max_thrust_per_motor_n && thrust > 1e-12) {
        const double scale = vehicle.max_thrust_per_motor_n / thrust;
        rotor.forward_n *= scale;
        rotor.upward_n *= scale;
    }
}

}  // namespace

Quaternion Quaternion::from_axis_angle(const Vec3& axis, double angle_rad) {
    const Vec3 unit = axis.normalized();
    const double half = 0.5 * angle_rad;
    const double sine = std::sin(half);
    return {std::cos(half), unit.x*sine, unit.y*sine, unit.z*sine};
}

Quaternion Quaternion::from_euler(double roll_rad, double pitch_rad, double yaw_rad) {
    const double cr = std::cos(roll_rad*0.5);
    const double sr = std::sin(roll_rad*0.5);
    const double cp = std::cos(pitch_rad*0.5);
    const double sp = std::sin(pitch_rad*0.5);
    const double cy = std::cos(yaw_rad*0.5);
    const double sy = std::sin(yaw_rad*0.5);
    return Quaternion{
        cr*cp*cy + sr*sp*sy,
        sr*cp*cy - cr*sp*sy,
        cr*sp*cy + sr*cp*sy,
        cr*cp*sy - sr*sp*cy,
    }.normalized();
}

Quaternion Quaternion::from_two_vectors(Vec3 from, Vec3 to) {
    from = from.normalized();
    to = to.normalized();
    const double cosine = Vec3::dot(from, to);
    if (cosine > 1.0 - 1e-10) {
        return identity();
    }
    if (cosine < -1.0 + 1e-10) {
        Vec3 axis = Vec3::cross({1.0, 0.0, 0.0}, from);
        if (axis.squared_norm() < 1e-10) {
            axis = Vec3::cross({0.0, 1.0, 0.0}, from);
        }
        return from_axis_angle(axis, kPi);
    }
    const Vec3 axis = Vec3::cross(from, to);
    return Quaternion{1.0 + cosine, axis.x, axis.y, axis.z}.normalized();
}

Quaternion Quaternion::normalized() const {
    const double n = norm();
    return n < 1e-15 ? identity() : Quaternion{w/n, x/n, y/n, z/n};
}

void Quaternion::normalize_in_place() {
    *this = normalized();
}

Quaternion Quaternion::inverse() const {
    const double n2 = squared_norm();
    if (n2 < 1e-15) {
        return identity();
    }
    return {w/n2, -x/n2, -y/n2, -z/n2};
}

Vec3 Quaternion::rotate(const Vec3& vector) const {
    const Quaternion q = normalized();
    const Quaternion v{0.0, vector.x, vector.y, vector.z};
    const Quaternion r = q * v * q.conjugate();
    return {r.x, r.y, r.z};
}

Vec3 Quaternion::inverse_rotate(const Vec3& vector) const {
    return inverse().rotate(vector);
}

void Quaternion::integrate_body_rate(const Vec3& omega_rad_s, double dt_seconds) {
    const Quaternion omega{0.0, omega_rad_s.x, omega_rad_s.y, omega_rad_s.z};
    const Quaternion derivative = (*this) * omega;
    w += 0.5 * derivative.w * dt_seconds;
    x += 0.5 * derivative.x * dt_seconds;
    y += 0.5 * derivative.y * dt_seconds;
    z += 0.5 * derivative.z * dt_seconds;
    normalize_in_place();
}

Vec3 Quaternion::to_euler() const {
    const Quaternion q = normalized();
    const double sinr_cosp = 2.0*(q.w*q.x + q.y*q.z);
    const double cosr_cosp = 1.0 - 2.0*(q.x*q.x + q.y*q.y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    const double sinp = 2.0*(q.w*q.y - q.z*q.x);
    const double pitch = std::asin(clamp(sinp, -1.0, 1.0));

    const double siny_cosp = 2.0*(q.w*q.z + q.x*q.y);
    const double cosy_cosp = 1.0 - 2.0*(q.y*q.y + q.z*q.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);
    return {roll, pitch, yaw};
}

void Pid::reset() {
    integral_ = 0.0;
    previous_error_ = 0.0;
    initialized_ = false;
}

double Pid::update(
    double error,
    double dt_seconds,
    double integration_scale) {
    if (dt_seconds <= 0.0) {
        return 0.0;
    }
    const double scale = clamp(integration_scale, 0.0, 1.0);
    integral_ += scale*error*dt_seconds;
    if (config_.integral_limit > 0.0) {
        integral_ = clamp(integral_, -config_.integral_limit, config_.integral_limit);
    }
    double derivative = 0.0;
    if (initialized_) {
        derivative = (error - previous_error_) / dt_seconds;
    }
    previous_error_ = error;
    initialized_ = true;

    double output = config_.kp*error + config_.ki*integral_ + config_.kd*derivative;
    if (config_.output_limit > 0.0) {
        output = clamp(output, -config_.output_limit, config_.output_limit);
    }
    return output;
}

void AttitudeEstimator::reset() {
    attitude_ = Quaternion::identity();
    integral_correction_rad_s_ = {};
    initialized_ = false;
}

void AttitudeEstimator::initialize_from_accelerometer(const ImuSample& sample) {
    if (sample.accel_m_s2.squared_norm() < 1e-9) {
        return;
    }
    const Vec3 measured_up_body = sample.accel_m_s2.normalized();
    attitude_ = Quaternion::from_two_vectors(measured_up_body, {0.0, 0.0, 1.0});
    initialized_ = true;
}

void AttitudeEstimator::update(
    const ImuSample& sample,
    double dt_seconds,
    double accelerometer_correction_scale) {
    if (dt_seconds <= 0.0) {
        return;
    }
    if (!initialized_) {
        initialize_from_accelerometer(sample);
        if (!initialized_) {
            return;
        }
    }

    Vec3 proportional_correction{};
    const double accel_magnitude = sample.accel_m_s2.norm();
    const double accel_g = accel_magnitude / kGravity;
    if (accel_magnitude > 1e-9 &&
        accel_g >= parameters_.accel_gate_min_g &&
        accel_g <= parameters_.accel_gate_max_g) {
        const Vec3 measured_up_body = sample.accel_m_s2 / accel_magnitude;
        const Vec3 predicted_up_body = attitude_.inverse_rotate({0.0, 0.0, 1.0});
        const double innovation_angle = std::acos(clamp(
            Vec3::dot(measured_up_body, predicted_up_body), -1.0, 1.0));

        if (innovation_angle <= parameters_.innovation_gate_rad) {
            const Vec3 gravity_error = Vec3::cross(measured_up_body, predicted_up_body);
            const double correction_scale = clamp(
                accelerometer_correction_scale, 0.0, 1.0);
            proportional_correction =
                correction_scale*parameters_.accelerometer_kp*gravity_error;
            integral_correction_rad_s_ +=
                correction_scale*parameters_.accelerometer_ki*gravity_error*dt_seconds;
            const double limit = parameters_.integral_correction_limit_rad_s;
            integral_correction_rad_s_.x = clamp(integral_correction_rad_s_.x, -limit, limit);
            integral_correction_rad_s_.y = clamp(integral_correction_rad_s_.y, -limit, limit);
            integral_correction_rad_s_.z = clamp(integral_correction_rad_s_.z, -limit, limit);
        }
    }

    const Vec3 corrected_gyro =
        sample.gyro_rad_s - gyro_bias_rad_s_ +
        proportional_correction + integral_correction_rad_s_;
    attitude_.integrate_body_rate(corrected_gyro, dt_seconds);
}

ActuatorCommand ControlAllocator::allocate(
    double vertical_force_body_n,
    const Vec3& torque_body_n_m) const {
    const double arm = vehicle_.rotor_arm_m;
    const double height = vehicle_.rotor_height_above_cg_m;

    RotorVector left{};
    RotorVector right{};
    // FLU geometry: left rotor y=+arm, right rotor y=-arm, both z=+height.
    left.upward_n = 0.5*(vertical_force_body_n + torque_body_n_m.x/arm);
    right.upward_n = 0.5*(vertical_force_body_n - torque_body_n_m.x/arm);
    left.forward_n = 0.5*(torque_body_n_m.y/height - torque_body_n_m.z/arm);
    right.forward_n = 0.5*(torque_body_n_m.y/height + torque_body_n_m.z/arm);

    constrain_rotor(left, vehicle_);
    constrain_rotor(right, vehicle_);

    return {
        std::hypot(left.forward_n, left.upward_n),
        std::hypot(right.forward_n, right.upward_n),
        std::atan2(left.forward_n, left.upward_n),
        std::atan2(right.forward_n, right.upward_n),
    };
}

FlightController::FlightController(VehicleParameters vehicle, ControllerParameters controller)
    : vehicle_(vehicle),
      controller_(controller),
      roll_pid_(controller.roll_rate_pid),
      pitch_pid_(controller.pitch_rate_pid),
      yaw_pid_(controller.yaw_rate_pid),
      allocator_(vehicle) {}

void FlightController::reset() {
    roll_pid_.reset();
    pitch_pid_.reset();
    yaw_pid_.reset();
    altitude_integral_m_s2_ = 0.0;
}

ControlOutput FlightController::update(
    const AttitudeSetpoint& setpoint,
    const Quaternion& estimated_attitude,
    const ImuSample& imu,
    const AltitudeSample& altitude,
    double dt_seconds,
    double integration_scale) {
    Quaternion error_q = estimated_attitude.inverse() * setpoint.attitude_body_to_world;
    error_q.normalize_in_place();
    if (error_q.w < 0.0) {
        error_q = {-error_q.w, -error_q.x, -error_q.y, -error_q.z};
    }
    const Vec3 attitude_error{2.0*error_q.x, 2.0*error_q.y, 2.0*error_q.z};
    Vec3 desired_rate{
        controller_.attitude_proportional.x*attitude_error.x,
        controller_.attitude_proportional.y*attitude_error.y,
        controller_.attitude_proportional.z*attitude_error.z,
    };
    desired_rate.x = clamp(desired_rate.x, -controller_.max_body_rate_rad_s.x, controller_.max_body_rate_rad_s.x);
    desired_rate.y = clamp(desired_rate.y, -controller_.max_body_rate_rad_s.y, controller_.max_body_rate_rad_s.y);
    desired_rate.z = clamp(desired_rate.z, -controller_.max_body_rate_rad_s.z, controller_.max_body_rate_rad_s.z);

    const Vec3 rate_error = desired_rate - imu.gyro_rad_s;
    const Vec3 torque{
        roll_pid_.update(rate_error.x, dt_seconds, integration_scale),
        pitch_pid_.update(rate_error.y, dt_seconds, integration_scale),
        yaw_pid_.update(rate_error.z, dt_seconds, integration_scale),
    };

    const double altitude_error = setpoint.altitude_m - altitude.altitude_m;
    const double vertical_velocity_error =
        setpoint.vertical_velocity_m_s - altitude.vertical_velocity_m_s;
    altitude_integral_m_s2_ +=
        clamp(integration_scale, 0.0, 1.0)*
        controller_.altitude_ki_m_s3_per_m * altitude_error * dt_seconds;
    altitude_integral_m_s2_ = clamp(
        altitude_integral_m_s2_,
        -controller_.altitude_integral_limit_m_s2,
        controller_.altitude_integral_limit_m_s2);

    double vertical_accel =
        controller_.altitude_kp_m_s2_per_m*altitude_error +
        controller_.vertical_velocity_kd_per_s*vertical_velocity_error +
        altitude_integral_m_s2_;
    vertical_accel = clamp(
        vertical_accel,
        -controller_.max_vertical_accel_m_s2,
        controller_.max_vertical_accel_m_s2);

    const double world_up_force = vehicle_.mass_kg*(kGravity + vertical_accel);
    const double body_up_projection = std::max(
        0.35,
        estimated_attitude.rotate({0.0, 0.0, 1.0}).z);
    const double vertical_force_body = std::max(0.0, world_up_force/body_up_projection);

    return {torque, vertical_force_body, allocator_.allocate(vertical_force_body, torque)};
}

void TiltrotorSim::reset(const VehicleState& initial_state) {
    state_ = initial_state;
    state_.attitude_body_to_world.normalize_in_place();
    actuators_ = {};
    faults_ = {};
}

double TiltrotorSim::first_order(double current, double target, double tau, double dt) {
    if (dt <= 0.0) {
        return current;
    }
    if (tau <= 1e-9) {
        return target;
    }
    return current + (1.0 - std::exp(-dt/tau))*(target-current);
}

double TiltrotorSim::servo_step(double current, double target, bool stuck, double dt) const {
    if (stuck || dt <= 0.0) {
        return current;
    }
    target = clamp(target, -parameters_.max_hover_tilt_rad, parameters_.max_hover_tilt_rad);
    const double filtered = first_order(current, target, parameters_.servo_time_constant_s, dt);
    const double max_delta = parameters_.max_servo_rate_rad_s*dt;
    return current + clamp(filtered-current, -max_delta, max_delta);
}

void TiltrotorSim::step(
    const ActuatorCommand& command,
    const EnvironmentInput& environment,
    double dt_seconds) {
    if (dt_seconds <= 0.0) {
        return;
    }
    actuators_.left_thrust_n = first_order(
        actuators_.left_thrust_n,
        clamp(command.left_thrust_n, 0.0, parameters_.max_thrust_per_motor_n),
        parameters_.motor_time_constant_s,
        dt_seconds);
    actuators_.right_thrust_n = first_order(
        actuators_.right_thrust_n,
        clamp(command.right_thrust_n, 0.0, parameters_.max_thrust_per_motor_n),
        parameters_.motor_time_constant_s,
        dt_seconds);
    actuators_.left_tilt_rad = servo_step(
        actuators_.left_tilt_rad, command.left_tilt_rad, faults_.left_servo_stuck, dt_seconds);
    actuators_.right_tilt_rad = servo_step(
        actuators_.right_tilt_rad, command.right_tilt_rad, faults_.right_servo_stuck, dt_seconds);

    const double left_thrust = actuators_.left_thrust_n*clamp(faults_.left_motor_efficiency, 0.0, 1.2);
    const double right_thrust = actuators_.right_thrust_n*clamp(faults_.right_motor_efficiency, 0.0, 1.2);
    const Vec3 left_force{
        left_thrust*std::sin(actuators_.left_tilt_rad), 0.0,
        left_thrust*std::cos(actuators_.left_tilt_rad)};
    const Vec3 right_force{
        right_thrust*std::sin(actuators_.right_tilt_rad), 0.0,
        right_thrust*std::cos(actuators_.right_tilt_rad)};
    const Vec3 left_position{0.0, parameters_.rotor_arm_m, parameters_.rotor_height_above_cg_m};
    const Vec3 right_position{0.0, -parameters_.rotor_arm_m, parameters_.rotor_height_above_cg_m};

    const Vec3 velocity_body = state_.attitude_body_to_world.inverse_rotate(state_.velocity_world_m_s);
    const Vec3 wind_body = state_.attitude_body_to_world.inverse_rotate(environment.wind_velocity_world_m_s);
    const Vec3 relative_air_body = velocity_body - wind_body;
    const Vec3 drag_force = -component_multiply(parameters_.linear_drag_body_n_per_m_s, relative_air_body);
    const Vec3 angular_damping = -component_multiply(
        parameters_.angular_damping_n_m_per_rad_s,
        state_.angular_velocity_body_rad_s);

    const Vec3 force_body = left_force + right_force + drag_force;
    const Vec3 torque_body =
        Vec3::cross(left_position, left_force) +
        Vec3::cross(right_position, right_force) +
        angular_damping + environment.external_torque_body_n_m;

    const Vec3 angular_momentum = inertia_multiply(parameters_.inertia_kg_m2, state_.angular_velocity_body_rad_s);
    const Vec3 gyroscopic = Vec3::cross(state_.angular_velocity_body_rad_s, angular_momentum);
    const Vec3 angular_acceleration = inertia_inverse_multiply(
        parameters_.inertia_kg_m2,
        torque_body - gyroscopic);
    state_.angular_velocity_body_rad_s += angular_acceleration*dt_seconds;
    state_.attitude_body_to_world.integrate_body_rate(state_.angular_velocity_body_rad_s, dt_seconds);

    const Vec3 force_world =
        state_.attitude_body_to_world.rotate(force_body) + environment.external_force_world_n;
    state_.linear_acceleration_world_m_s2 =
        force_world/parameters_.mass_kg + Vec3{0.0, 0.0, -kGravity};
    state_.velocity_world_m_s += state_.linear_acceleration_world_m_s2*dt_seconds;
    state_.position_world_m += state_.velocity_world_m_s*dt_seconds;

    if (state_.position_world_m.z < 0.0) {
        state_.position_world_m.z = 0.0;
        state_.velocity_world_m_s.z = std::max(0.0, state_.velocity_world_m_s.z);
    }
}

double VirtualSensors::gaussian(double standard_deviation) {
    return standard_deviation*normal_(random_);
}

ImuSample VirtualSensors::sample_imu(const VehicleState& state) {
    const Vec3 gravity_world{0.0, 0.0, -kGravity};
    const Vec3 specific_force_world = state.linear_acceleration_world_m_s2 - gravity_world;
    const Vec3 specific_force_body = state.attitude_body_to_world.inverse_rotate(specific_force_world);
    return {
        {
            state.angular_velocity_body_rad_s.x + parameters_.gyro_bias_rad_s.x + gaussian(parameters_.gyro_noise_std_rad_s),
            state.angular_velocity_body_rad_s.y + parameters_.gyro_bias_rad_s.y + gaussian(parameters_.gyro_noise_std_rad_s),
            state.angular_velocity_body_rad_s.z + parameters_.gyro_bias_rad_s.z + gaussian(parameters_.gyro_noise_std_rad_s),
        },
        {
            specific_force_body.x + gaussian(parameters_.accel_noise_std_m_s2),
            specific_force_body.y + gaussian(parameters_.accel_noise_std_m_s2),
            specific_force_body.z + gaussian(parameters_.accel_noise_std_m_s2),
        },
    };
}

AltitudeSample VirtualSensors::sample_altitude(const VehicleState& state) {
    return {
        state.position_world_m.z + gaussian(parameters_.altitude_noise_std_m),
        state.velocity_world_m_s.z + gaussian(parameters_.vertical_velocity_noise_std_m_s),
    };
}

}  // namespace ayex
